# ----- [Step 2] learn_cpts.py: the CPTs of both networks from labeled rows -----
"""Learn the CPTs of the feature network and of the door network by counting, with Laplace smoothing (one pseudo-
count per cell), from a labeled CSV of label_windows.py, and compare them with the starting CPTs.

    python3 tools/learn_cpts.py logs/sim_labeled.csv -o logs/cpts_sim.json
    python3 tools/learn_cpts.py logs/real_labeled.csv -o logs/cpts_real.json --compare logs/cpts_sim.json
    ros2 run m3d mission --cpts logs/cpts_real.json ...        # the mission with learned CPTs

The JSON holds prior_c, p_hit, p_multi, p_bump (rows flat, leg, none) and, when the CSV has door rows of both labels,
prior_d, p_a, p_g, p_f, p_k (index 0 door, 1 other). Rows with an empty label are skipped."""
import argparse
import csv
import json

import numpy as np

C = {'flat': 0, 'leg': 1, 'none': 2}
START = dict(prior_c=[0.25, 0.10, 0.65], p_hit=[[0.05, 0.15, 0.80], [0.45, 0.45, 0.10], [0.97, 0.025, 0.005]],
             p_multi=[0.60, 0.10, 0.01], p_bump=[0.10, 0.30, 0.01], prior_d=0.2, p_a=[0.95, 0.50],
             p_g=[[0.05, 0.90, 0.05], [0.45, 0.25, 0.30]], p_f=[0.90, 0.15], p_k=[0.05, 0.40])


def learn(rows, alpha=1.0):
    win = [r for r in rows if r['kind'] == 'win' and r['label']]
    n_c = np.full(3, alpha)
    hit, multi, bump = np.full((3, 3), alpha), np.full((3, 2), alpha), np.full((3, 2), alpha)
    for r in win:
        c = C[r['label']]
        n_c[c] += 1
        hit[c, int(r['e_hit'])] += 1
        multi[c, int(r['e_multi'])] += 1
        bump[c, int(r['e_bump'])] += 1
    out = dict(n_windows=len(win), counts_c=(n_c - alpha).astype(int).tolist(), prior_c=(n_c / n_c.sum()).tolist(),
               p_hit=(hit / hit.sum(1, keepdims=True)).tolist(), p_multi=(multi[:, 1] / multi.sum(1)).tolist(),
               p_bump=(bump[:, 1] / bump.sum(1)).tolist())
    door = [r for r in rows if r['kind'] == 'door' and r['label']]
    labs = {r['label'] for r in door}
    if labs == {'door', 'other'}:
        nd = np.full(2, alpha)
        a, f, k = (np.full((2, 2), alpha) for _ in range(3))
        g = np.full((2, 3), alpha)
        for r in door:
            d = 0 if r['label'] == 'door' else 1
            nd[d] += 1
            a[d, int(r['a'])] += 1
            f[d, int(r['f'])] += 1
            k[d, int(r['k'])] += 1
            g[d, int(r['g'])] += 1
        out.update(n_door=int(nd[0] - alpha), n_other=int(nd[1] - alpha), prior_d=float(nd[0] / nd.sum()),
                   p_a=(a[:, 1] / a.sum(1)).tolist(), p_g=(g / g.sum(1, keepdims=True)).tolist(),
                   p_f=(f[:, 1] / f.sum(1)).tolist(), p_k=(k[:, 1] / k.sum(1)).tolist())
    else:
        out.update(n_door=sum(r['label'] == 'door' for r in door), n_other=sum(r['label'] == 'other' for r in door))
        print(f'door network NOT learned (kept the starting CPTs): {out["n_door"]} door and {out["n_other"]} other '
              f'events, and both labels are needed (run more trials, or collect door events with --learn-door)')
    return out


def show(name, new, old):
    """Print each learned probability beside the other set; flag differences of 0.15 or more."""
    for key in ('prior_c', 'p_hit', 'p_multi', 'p_bump', 'prior_d', 'p_a', 'p_g', 'p_f', 'p_k'):
        if key not in new:
            continue
        a, b = np.ravel(new[key]), np.ravel(old[key])
        flag = '  <-- 0.15 or more' if np.max(np.abs(a - b)) >= 0.15 else ''
        print(f'{key:8s} {name}: ' + ' '.join(f'{x:.3f}' for x in a) + f'\n{"":8s} other: '
              + ' '.join(f'{x:.3f}' for x in b) + flag)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('labeled')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--compare', help='another CPT JSON (default: the starting CPTs)')
    a = ap.parse_args()
    out = learn(list(csv.DictReader(open(a.labeled))))
    json.dump(out, open(a.out, 'w'), indent=1)
    print(f'{out["n_windows"]} windows (flat, leg, none = {out["counts_c"]}), '
          f'{out["n_door"]} door and {out["n_other"]} other events'
          f'{"" if "p_a" in out else " (door network not learned)"} -> {a.out}')
    show('learned', out, json.load(open(a.compare)) if a.compare else START)


if __name__ == '__main__':
    main()
