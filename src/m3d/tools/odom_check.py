# ----- [Step 8] odom_check.py: odometry, floor sensor and IMU against the tape -----
"""Drive the robot's built-in 1 m straight line or full turn and compare /odom, /mouse and /imu with the tape.
Appends one row per run to logs/odom_check.csv (these errors go into Step 11).

    python3 tools/odom_check.py drive --distance 1.0          # then type the distance measured on the tape
    python3 tools/odom_check.py turn                           # a full turn, 2 pi rad
    add --tape 0.987 to give the tape value on the command line; -p use_sim_time:=true in simulation"""
import argparse
import csv
import math
import os
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from irobot_create_msgs.action import DriveDistance, RotateAngle
from irobot_create_msgs.msg import Mouse


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Check(Node):
    def __init__(self):
        super().__init__('m3d_odom_check')
        self.odom = self.mouse = None
        self.yaw_prev, self.yaw_sum = None, 0.0                      # unwrapped IMU yaw
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m.pose.pose.position),
                                 qos_profile_sensor_data)
        self.create_subscription(Mouse, '/mouse', lambda m: setattr(self, 'mouse', (m.integrated_x,
                                 m.integrated_y)), qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)

    def on_imu(self, m):
        y = yaw_of(m.orientation)
        if self.yaw_prev is not None:
            self.yaw_sum += math.atan2(math.sin(y - self.yaw_prev), math.cos(y - self.yaw_prev))
        self.yaw_prev = y

    def run_action(self, kind, goal):
        c = ActionClient(self, kind, '/drive_distance' if kind is DriveDistance else '/rotate_angle')
        if not c.wait_for_server(timeout_sec=10):
            sys.exit('action server not found: is the robot connected and undocked?')
        f = c.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f, timeout_sec=10)
        if not f.done() or not f.result().accepted:     # a rejected goal never produces a result
            sys.exit('goal rejected: is the robot undocked, with no hazard (bump, cliff) active?')
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, r, timeout_sec=120)
        if not r.done():
            sys.exit('no result after 120 s: the robot did not finish the motion')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=('drive', 'turn'))
    ap.add_argument('--distance', type=float, default=1.0)
    ap.add_argument('--tape', type=float, help='measured distance (m), or the turn error in degrees')
    ap.add_argument('--out', default='logs/odom_check.csv')
    a, ros = ap.parse_known_args()
    rclpy.init(args=ros)
    n = Check()
    t = time.time()
    while (n.odom is None or n.yaw_prev is None) and time.time() - t < 10:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.odom is None:
        sys.exit('no /odom')
    o0, m0, y0 = n.odom, n.mouse, n.yaw_sum
    if a.mode == 'drive':
        n.run_action(DriveDistance, DriveDistance.Goal(distance=a.distance, max_translation_speed=0.1))
    else:
        n.run_action(RotateAngle, RotateAngle.Goal(angle=2 * math.pi, max_rotation_speed=0.5))
    for _ in range(20):
        rclpy.spin_once(n, timeout_sec=0.05)
    d_odom = math.hypot(n.odom.x - o0.x, n.odom.y - o0.y)
    d_mouse = math.hypot(n.mouse[0] - m0[0], n.mouse[1] - m0[1]) if m0 and n.mouse else float('nan')
    turn = n.yaw_sum - y0
    if a.tape is None:
        a.tape = float(input('tape: distance driven (m)? ' if a.mode == 'drive' else
                             'tape: final heading error against the start mark (deg, + = turned too far)? '))
    if a.mode == 'drive':
        row = dict(mode='drive', commanded=a.distance, tape=a.tape, odom=round(d_odom, 4), mouse=round(d_mouse, 4),
                   odom_err=round(d_odom - a.tape, 4), mouse_err=round(d_mouse - a.tape, 4), imu_turn_deg='')
    else:
        true = 360.0 + a.tape
        row = dict(mode='turn', commanded=360.0, tape=a.tape, odom='', mouse='', odom_err='', mouse_err='',
                   imu_turn_deg=round(math.degrees(turn), 2), imu_err_deg=round(math.degrees(turn) - true, 2))
    print(row)
    new = not os.path.exists(a.out)
    os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
    with open(a.out, 'a', newline='') as f:
        w = csv.DictWriter(f, ['mode', 'commanded', 'tape', 'odom', 'mouse', 'odom_err', 'mouse_err', 'imu_turn_deg',
                               'imu_err_deg'])
        if new:
            w.writeheader()
        w.writerow(row)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
