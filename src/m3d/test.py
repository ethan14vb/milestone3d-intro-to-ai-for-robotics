import csv, collections
rows = list(csv.DictReader(open('logs/ir_raw.csv')))
by_s = collections.defaultdict(list)
for r in rows:
    if r['target'] == 'wall':
        by_s[r['sensor']].append((float(r['dist']), float(r['value'])))
    for k, pts in by_s.items():
        dmin = min(d for d, _ in pts)
        dmax = max(d for d, _ in pts)
        far = sorted(v for d, v in pts if d >= dmax - 1e-9)
        floor = far[int(0.99 * (len(far) - 1))]
        imin = max(floor * 1.5, floor + 10)
        n_use = sum(v > imin for _, v in pts)
        vmax = max(v for _, v in pts)
        print(f'{k:20s} n={len(pts):4d} d=[{dmin}, {dmax}] vmax={vmax:6.1f} floor~={floor:6.1f} i_min~={imin:6.1f} use={n_use}')
