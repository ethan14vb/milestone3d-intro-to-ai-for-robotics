# ----- [Step 5] plot_trials.py: the trajectories and the measures of the simulated trials -----
"""The true paths of all trials over the known map, one panel per world (green: STOP in the doorway, red: failure),
and the table of measures with the success rate and its 95% Wilson interval.

    python3 tools/plot_trials.py logs/sim_trials.csv -o logs/sim_trials.png"""
import argparse
import csv
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                                  # noqa: E402
import numpy as np                                                               # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'provided'))
from room206 import GridMap                                                      # noqa: E402

COLORS = {0: (1, 1, 1), 1: (.3, .3, .3), 2: (.55, .4, .25), 3: (.8, .65, .45), 4: (.6, .8, 1), 5: (.85, .9, 1),
          6: (.9, .8, .6), 9: (.75, .75, .75)}       # free wall cabinet table door alcove chairs outside


def wilson(k, n, z=1.96):
    """95% Wilson score interval of a success rate k / n."""
    if n == 0:
        return 0.0, 1.0
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return c - h, c + h


def draw_map(ax, m):
    img = np.array([[COLORS.get(int(v), (1, 0, 1)) for v in row] for row in m.g])
    ax.imshow(img, origin='lower', extent=(m.x0, m.x0 + m.res * m.nx, m.y0, m.y0 + m.res * m.ny), alpha=0.7)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('-o', '--out')
    ap.add_argument('--map', default='worlds/map206_labels.csv')
    a = ap.parse_args()
    recs = list(csv.DictReader(open(a.csv)))
    d = os.path.dirname(a.csv)
    m = GridMap(a.map)
    worlds = sorted({r['world'] for r in recs})
    fig, axs = plt.subplots(1, len(worlds), figsize=(4.2 * len(worlds), 6.4), squeeze=False)
    for ax, w in zip(axs[0], worlds):
        draw_map(ax, m)
        rs = [r for r in recs if r['world'] == w]
        for r in rs:
            col = 'g' if r['success'] == '1' else 'r'
            p = os.path.join(d, f'{w}_{r["k"]}.path.json')
            if os.path.exists(p):
                import json
                pts = json.load(open(p))
                ax.plot([q[1] for q in pts], [q[2] for q in pts], color=col, lw=0.7)
            ax.plot(float(r['end_x']), float(r['end_y']), 'o', ms=3, color=col)
        ax.set_title(f'{w}: {sum(r["success"] == "1" for r in rs)}/{len(rs)} in the doorway', fontsize=9)
        ax.set_aspect('equal')
        ax.set_xlim(-1.0, 9.2)
        ax.set_ylim(-0.4, 11.4)
    fig.tight_layout()
    out = a.out or a.csv.replace('.csv', '.png')
    fig.savefig(out, dpi=120)
    print(f'{"world":12s} {"k":>2s} {"ok":>3s} {"err":>6s} {"t":>6s} {"dist":>6s} {"bumps":>5s}  result')
    for r in recs:
        print(f'{r["world"]:12s} {r["k"]:>2s} {"yes" if r["success"] == "1" else "no":>3s} {float(r["stop_err"]):6.2f} '
              f'{float(r["t"]):6.1f} {float(r["dist"]):6.2f} {int(r["bumps"]):5d}  {r["result"]}')
    n, k = len(recs), sum(r['success'] == '1' for r in recs)
    lo, hi = wilson(k, n)
    ok = [r for r in recs if r['success'] == '1']
    print(f'success {k}/{n} = {100 * k / max(n, 1):.0f}% (95% Wilson interval {100 * lo:.0f}-{100 * hi:.0f}%)')
    if ok:
        print('successful trials: median stop error {:.2f} m, median time {:.0f} s, mean bumps {:.1f}'.format(
            np.median([float(r['stop_err']) for r in ok]), np.median([float(r['t']) for r in ok]),
            np.mean([int(r['bumps']) for r in ok])))
    print('->', out)


if __name__ == '__main__':
    main()
