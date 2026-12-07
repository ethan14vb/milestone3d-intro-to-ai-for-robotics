# ----- [Step 11] replay.py: the real bags through the filter, offline -----
"""Feed a recorded bag to the mission's callbacks (the filter only: no planner, no commands) and write the belief
along the real route, once per second, with the evidence windows as WIN lines.

    python3 tools/replay.py logs/real_4 -o logs/replay_4 [--calib logs/ir_calib.json] [--cpts logs/cpts_real.json]
    -> logs/replay_4.csv (t, x, y, theta, sd, feat), logs/replay_4.log (WIN lines for label_windows.py --suggest),
       logs/replay_4.png (the belief mean and its RMS radius over the map)

The clock is the bag's: Mission.now() is replaced by the time of the message being replayed. The door check and
its anchor are decisions of the executor, so they are not replayed; the DOORNET lines recorded on /m3d/status are
copied into the log, and after a door check the replayed belief can differ from the one the robot had."""
import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, 'tools'))
sys.path.insert(0, os.path.join(HERE, 'm3d'))
from bag import read                                                               # noqa: E402
import mission as M                                                                 # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--calib')
    ap.add_argument('--cpts')
    a = ap.parse_args()
    margs, _ = M.arguments(['--log-windows'] + (['--calib', a.calib] if a.calib else [])
                           + (['--cpts', a.cpts] if a.cpts else []))
    if a.calib:
        c = json.load(open(a.calib))
        M.CALIB.update({k: (v['I0'], v['s']) for k, v in c['sensors'].items()})
        M.I_MIN = c.get('I_min', M.I_MIN)
    if a.cpts:
        M.load_cpts(a.cpts)
    M.rclpy.init()
    n = M.Mission(margs)
    clock = [0.0]
    n.now = lambda: clock[0]                                     # the bag's time
    log = open(a.out + '.log', 'w')
    sys.stdout = log                                             # WIN lines and status lines go to the log
    rows, t_next = [], None
    cb = {'/ir_intensity': n.on_ir, '/hazard_detection': n.on_hazard, '/imu': n.on_imu, '/odom': n.on_odom}
    for t, topic, m in read(a.bag, set(cb) | {'/m3d/status'}):
        clock[0] = t
        if topic == '/m3d/status':
            print(f'[recorded] {m.data}')
            continue
        cb[topic](m)
        if n.yaw0 is None or n.odom_prev is None:
            continue
        if n.t0 is None:
            n.t0, t_next = t, t
        n.window()
        if t >= t_next:
            x, y = n.mean()
            rows.append(dict(t=round(t - n.t0, 2), x=round(x, 3), y=round(y, 3), theta=round(n.theta, 3),
                             sd=round(n.spread(), 3), feat=''.join(n.feat.get(s, '-') for s in 'LFR')))
            t_next += 1.0
    sys.stdout = sys.__stdout__
    with open(a.out + '.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, ['t', 'x', 'y', 'theta', 'sd', 'feat'])
        w.writeheader()
        w.writerows(rows)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from plot_trials import draw_map
    fig, ax = plt.subplots(figsize=(4.5, 6.4))
    draw_map(ax, n.m)
    xs, ys, sd = (np.array([r[k] for r in rows]) for k in ('x', 'y', 'sd'))
    ax.plot(xs, ys, 'b-', lw=0.8, label='belief mean (replayed)')
    for x, y, s in list(zip(xs, ys, sd))[::5]:
        ax.add_patch(plt.Circle((x, y), s, fill=False, color='b', lw=0.4))
    ax.set_aspect('equal')
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(a.out + '.png', dpi=120)
    print(f'{len(rows)} beliefs -> {a.out}.csv, {a.out}.log, {a.out}.png')
    n.destroy_node()
    M.rclpy.try_shutdown()


if __name__ == '__main__':
    main()
