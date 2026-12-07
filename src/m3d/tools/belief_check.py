# ----- [Step 3] belief_check.py: estimation error along a route and against the belief's radius -----
"""Is the belief calibrated? Reads the mission's per-second lines (est=(x,y,theta) sd=... gt=(x,y)) of the trial logs.

    python3 tools/belief_check.py logs/room206_v*.log                                 # all trials: the calibration
    python3 tools/belief_check.py logs/room206_v1_3.log --route --particles logs/p_v1_3 -o belief_v1_3.png

For all logs it prints the median error |mean - gt| and the fraction of samples in which the error exceeds twice
the belief's RMS radius (sd); for a calibrated belief it is about 2%. With --route (one log) it plots the error and
2 sd along the trial, and with --particles the particles, the true pose and the mean at every 2 m (the files saved
by mission.py --dump-particles DIR)."""
import argparse
import glob
import math
import os
import re

import numpy as np

LINE = re.compile(r'\[\s*([\d.]+)\] .*est=\(([-\d.]+),([-\d.]+),[-\d.]+\).* sd=([\d.]+).* gt=\(([-\d.]+),([-\d.]+)\)')


def samples(path):
    out = []
    for line in open(path, errors='replace'):
        m = LINE.search(line)
        if m and 'feat=' in line:                       # the per-second belief lines only
            t, x, y, sd, gx, gy = map(float, m.groups())
            out.append((t, math.hypot(x - gx, y - gy), sd))
    return np.array(out).reshape(-1, 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('logs', nargs='+')
    ap.add_argument('--route', action='store_true')
    ap.add_argument('--particles')
    ap.add_argument('--map', default='worlds/map206_labels.csv')
    ap.add_argument('-o', '--out', default='belief_check.png')
    a = ap.parse_args()
    missing = [p for p in a.logs if not os.path.isfile(p)]
    if missing:
        raise SystemExit(f'no such log: {missing[0]} (run the trials of Step 5 first; the logs are logs/<world>_<k>.log)')
    per = {os.path.basename(p): samples(p) for p in a.logs}
    if not any(len(v) for v in per.values()):
        raise SystemExit('no belief lines (est=... sd=... gt=...) in these logs: they must come from trial.py, which '
                         'starts the mission with --debug-gt')
    s = np.vstack([v for v in per.values() if len(v)])
    over = s[:, 1] > 2 * s[:, 2]
    print(f'{len(per)} logs, {len(s)} samples: median error {np.median(s[:, 1]):.3f} m, 90th percentile '
          f'{np.percentile(s[:, 1], 90):.3f} m, error > 2 sd in {100 * over.mean():.1f}% (calibrated: about 2%)')
    worst = sorted(per.items(), key=lambda kv: -(kv[1][:, 1] > 2 * kv[1][:, 2]).mean() if len(kv[1]) else 0)[:5]
    for name, v in worst:
        print(f'  {name}: error > 2 sd in {100 * (v[:, 1] > 2 * v[:, 2]).mean():.0f}%, max error {v[:, 1].max():.2f} m')
    if not a.route:
        return
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    v = per[os.path.basename(a.logs[0])]
    n = 2 if a.particles else 1
    fig, ax = plt.subplots(1, n, figsize=(6 * n, 4.5))
    ax = np.atleast_1d(ax)
    ax[0].plot(v[:, 0], v[:, 1], label='error |mean - gt|')
    ax[0].plot(v[:, 0], 2 * v[:, 2], '--', label='2 x RMS radius')
    ax[0].set_xlabel('time (s)')
    ax[0].set_ylabel('m')
    ax[0].legend()
    if a.particles:
        import sys
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'provided'))
        from room206 import GridMap
        m = GridMap(a.map)
        ax[1].imshow(m.occ, origin='lower', cmap='Greys', alpha=0.5,
                     extent=(m.x0, m.x0 + m.res * m.nx, m.y0, m.y0 + m.res * m.ny))
        dumps = sorted(glob.glob(os.path.join(a.particles, 'particles_*.npz')))
        if not dumps:
            raise SystemExit(f'no particles_*.npz in {a.particles} (run the mission with --dump-particles {a.particles})')
        for f in dumps:
            d = np.load(f)
            ax[1].scatter(d['x'], d['y'], s=1, alpha=0.3)
            ax[1].plot(*d['gt'], 'k+', ms=8)
            ax[1].plot(d['w'] @ d['x'], d['w'] @ d['y'], 'rx', ms=6)
        ax[1].set_title('particles every 2 m; + true pose, x mean')
        ax[1].set_aspect('equal')
    fig.tight_layout()
    fig.savefig(a.out, dpi=120)
    print('->', a.out)


if __name__ == '__main__':
    main()
