# ----- [Step 5] trial.py: one simulated trial inside the container -----
"""One Milestone 3D trial inside the simulation container: start the mission, record /sim_ground_truth_pose,
/hazard_detection and /m3d/status, wait for STOP or TIMEOUT, and append one row to the results CSV.

    python3 /m3d/trial.py <world> <k> /m3d/logs/sim_trials.csv [mission args...]

Next to the CSV it writes <world>_<k>.path.json (the true path, one point per 0.25 s) and <world>_<k>.log (the
mission's console, with the per-second belief lines used by tools/belief_check.py)."""
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from irobot_create_msgs.msg import HazardDetectionVector

HERE = os.path.dirname(os.path.abspath(__file__))
DOOR = (-0.075, 10.65)          # door center (site.yaml), in the middle of the west wall's thickness
OK = 0.35                       # success: STOP with the robot's center within this distance of the door center
FIELDS = ['world', 'k', 'result', 'success', 'stop_err', 't', 'dist', 'bumps', 'p_door', 'end_x', 'end_y',
          'wall_s', 'events']


class Watch(Node):
    """Records the measures; the mission never sees /sim_ground_truth_pose."""

    def __init__(self):
        super().__init__('m3d_watch')
        self.path, self.status, self.bumps, self.bumping = [], [], 0, False
        self.create_subscription(Odometry, '/sim_ground_truth_pose', self.on_gt, qos_profile_sensor_data)
        self.create_subscription(String, '/m3d/status', lambda m: self.status.append(m.data), 10)
        self.create_subscription(HazardDetectionVector, '/hazard_detection', self.on_hz, qos_profile_sensor_data)

    def on_gt(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec            # simulation time
        p = m.pose.pose.position
        if not self.path or t - self.path[-1][0] >= 0.25:
            self.path.append((round(t, 2), round(p.x, 3), round(p.y, 3)))

    def on_hz(self, m):
        """Count bumps as rising edges: a contact lasts several messages."""
        b = any(d.type == d.BUMP for d in m.detections)
        if b and not self.bumping:
            self.bumps += 1
        self.bumping = b


def main():
    world, k, out = sys.argv[1], sys.argv[2], sys.argv[3]
    os.makedirs(os.path.dirname(out), exist_ok=True)
    rclpy.init()
    n = Watch()
    log = '/tmp/mission.log'
    proc = subprocess.Popen(['python3', os.path.join(HERE, 'm3d', 'mission.py'), '--debug-gt', '--log-windows']
                            + sys.argv[4:] + ['--ros-args', '-p', 'use_sim_time:=true'],
                            stdout=open(log, 'w'), stderr=subprocess.STDOUT)
    t0 = time.time()
    # [team] the cutoff in simulated time: the mission's timeout (600 s, or --timeout) plus 60 s. The reference cut at
    # 1500 s of wall time, which at 2 simulations at once (about 0.33x real time here) ended trials at about 500 s of
    # simulated time, before the mission's own TIMEOUT, and recorded them as NO_RESULT. 4 h of wall time stays as a
    # guard against a hung simulation.
    args = sys.argv[4:]
    t_max = float(args[args.index('--timeout') + 1]) if '--timeout' in args else 600.0
    sim_t = lambda: n.path[-1][0] - n.path[0][0] if len(n.path) > 1 else 0.0
    while proc.poll() is None and sim_t() < t_max + 60 and time.time() - t0 < 4 * 3600:
        rclpy.spin_once(n, timeout_sec=0.1)
    for _ in range(10):                                         # the last status lines and poses
        rclpy.spin_once(n, timeout_sec=0.1)
    if proc.poll() is None:
        proc.kill()
    end = n.path[-1] if n.path else (0, math.nan, math.nan)
    d = math.hypot(end[1] - DOOR[0], end[2] - DOOR[1])
    stop = [s for s in n.status if s.startswith(('STOP', 'TIMEOUT'))]
    door = [s for s in n.status if s.startswith('DOORNET')]
    rec = dict(world=world, k=k, result=stop[-1].split(' est')[0] if stop else 'NO_RESULT',
               success=int(bool(stop and stop[-1].startswith('STOP') and d <= OK)), stop_err=round(d, 3),
               t=round(end[0] - (n.path[0][0] if n.path else 0), 1),
               dist=round(sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(n.path, n.path[1:])), 2),
               bumps=n.bumps, p_door=door[-1].split('P(door)=')[1].split()[0] if door else '',
               end_x=end[1], end_y=end[2], wall_s=round(time.time() - t0),
               events=' | '.join(s for s in n.status if s.startswith(('DOORNET', 'OBSTACLE', 'EDGE', 'RESET'))))
    new = not os.path.exists(out)
    with open(out, 'a', newline='') as f:
        w = csv.DictWriter(f, FIELDS)
        if new:
            w.writeheader()
        w.writerow(rec)
    base = os.path.join(os.path.dirname(out), f'{world}_{k}')
    json.dump(n.path, open(base + '.path.json', 'w'))
    shutil.copy(log, base + '.log')
    print(json.dumps(rec))


if __name__ == '__main__':
    main()
