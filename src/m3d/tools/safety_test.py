# ----- [Step 6] safety_test.py: the three safety behaviors, tested in simulation -----
"""Test in simulation the three behaviors required before the first robot session:
  1. limits:  every /cmd_vel the mission sends has |v| <= 0.2 m/s and |w| <= 1.2 rad/s (the mission's own limits
              are 0.15 and 1.0)
  2. stale:   when /ir_intensity falls silent (its publisher is frozen with SIGSTOP, as in a Wi-Fi drop), the robot
              stops within 1 s and drives on when the sensor returns
  3. Ctrl-C:  SIGINT to the mission while it drives: the last /cmd_vel is zero and the robot stops within 1 s

    docker run --rm -v "$PWD:/m3d" air-robotics:create3 /m3d/sim/in_sim.sh room206_v0 7.9 8.9 3.1416 \\
        python3 /m3d/tools/safety_test.py > logs/safety_test.txt 2>&1"""
import math
import os
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Probe(Node):
    def __init__(self):
        super().__init__('m3d_safety_test')
        self.cmds, self.pose = [], []
        self.create_subscription(TwistStamped, '/cmd_vel', lambda m: self.cmds.append(
            (time.time(), m.twist.linear.x, m.twist.angular.z)), 10)
        self.create_subscription(Odometry, '/sim_ground_truth_pose', lambda m: self.pose.append(
            (time.time(), m.pose.pose.position.x, m.pose.pose.position.y)), qos_profile_sensor_data)

    def spin_for(self, s):
        t = time.time() + s
        while time.time() < t:
            rclpy.spin_once(self, timeout_sec=0.05)

    def speed(self, window=0.5):
        """Speed of the true pose over the last window seconds (wall clock)."""
        p = [q for q in self.pose if q[0] >= time.time() - window]
        if len(p) < 2:
            return 0.0
        return math.hypot(p[-1][1] - p[0][1], p[-1][2] - p[0][2]) / max(p[-1][0] - p[0][0], 1e-3)

    def wait_moving(self, timeout=120):
        t = time.time() + timeout
        while time.time() < t:
            self.spin_for(0.2)
            if self.speed() > 0.03:
                return True
        return False

    def stops_within(self, s):
        """Spin until the robot's speed is below 1 cm/s; True when that happens within s seconds."""
        t0 = time.time()
        while time.time() - t0 < s + 2.0:
            self.spin_for(0.1)
            if time.time() - t0 > 0.3 and self.speed(0.3) < 0.01:
                return time.time() - t0 <= s + 0.3          # the speed estimate lags its 0.3 s window
        return False


def main():
    rclpy.init()
    n = Probe()
    log = open('/tmp/safety_mission.log', 'w')
    proc = subprocess.Popen(['python3', os.path.join(HERE, 'm3d', 'mission.py'), '--ros-args', '-p',
                             'use_sim_time:=true'], stdout=log, stderr=subprocess.STDOUT)
    res = {}
    if not n.wait_moving():
        print('the robot never moved; see /tmp/safety_mission.log')
    else:
        n.spin_for(5.0)
        # 2. stale sensor: freeze the IR publisher of the simulation
        n.wait_moving()
        subprocess.run(['pkill', '-STOP', '-f', 'ir_vector_sim.py'])
        res['stale: stops within 1 s'] = n.stops_within(1.0)
        n.spin_for(2.0)
        res['stale: stays stopped'] = n.speed(1.0) < 0.01
        subprocess.run(['pkill', '-CONT', '-f', 'ir_vector_sim.py'])
        res['stale: drives on after the sensor returns'] = n.wait_moving(60)
        # 3. Ctrl-C while driving
        n.wait_moving()
        proc.send_signal(signal.SIGINT)
        proc.wait(10)
        stopped = n.stops_within(1.0)
        n.spin_for(1.0)
        res['Ctrl-C: last command is zero'] = bool(n.cmds) and n.cmds[-1][1:] == (0.0, 0.0)
        res['Ctrl-C: robot stops within 1 s'] = stopped
    # 1. limits, over every command seen
    v = max((abs(c[1]) for c in n.cmds), default=0.0)
    w = max((abs(c[2]) for c in n.cmds), default=0.0)
    res[f'limits: max |v| = {v:.3f} <= 0.2, max |w| = {w:.3f} <= 1.2 ({len(n.cmds)} commands)'] = \
        bool(n.cmds) and v <= 0.2 and w <= 1.2
    if proc.poll() is None:
        proc.kill()
    for k, ok in res.items():
        print(('PASS ' if ok else 'FAIL ') + k)
    print('ALL PASS' if res and all(res.values()) else 'SOME FAILED')


if __name__ == '__main__':
    main()
