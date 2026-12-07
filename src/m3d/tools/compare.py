# ----- [Step 11] compare.py: simulated against real trials, and the two sets of CPTs -----
"""The measures of the simulated and of the real trials side by side (success rate with its 95% Wilson interval,
stop error, time, bumps), the two sets of learned CPTs, and the odometry check; --latex also writes the table for
the results section of the joint paper.

    python3 tools/compare.py logs/sim_trials.csv logs/real_trials.csv --cpts logs/cpts_sim.json logs/cpts_real.json \\
        [--odom logs/odom_check.csv] [--latex paper/results_table.tex]"""
import argparse
import csv
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_trials import wilson                                                      # noqa: E402
from learn_cpts import show                                                         # noqa: E402


def measures(path):
    r = list(csv.DictReader(open(path)))
    ok = [x for x in r if x['success'] == '1']
    k, n = len(ok), len(r)
    lo, hi = wilson(k, n)
    num = lambda rows, f: [float(x[f]) for x in rows if x.get(f) not in ('', None)]      # noqa: E731
    return dict(n=n, k=k, rate=k / max(n, 1), lo=lo, hi=hi, err=np.median(num(r, 'stop_err')) if r else np.nan,
                t=np.median(num(ok, 't')) if ok else np.nan, bumps=np.mean(num(r, 'bumps')) if r else np.nan)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('sim')
    ap.add_argument('real')
    ap.add_argument('--cpts', nargs=2, metavar=('SIM', 'REAL'))
    ap.add_argument('--odom')
    ap.add_argument('--latex')
    a = ap.parse_args()
    s, r = measures(a.sim), measures(a.real)
    print(f'{"":10s} {"success":>9s} {"95% Wilson":>13s} {"stop err":>9s} {"time":>7s} {"bumps":>6s}')
    for name, m in (('simulated', s), ('real', r)):
        print(f'{name:10s} {m["k"]:3d}/{m["n"]:<3d}{100 * m["rate"]:3.0f}% {100 * m["lo"]:5.0f}-{100 * m["hi"]:3.0f}% '
              f'{m["err"]:9.2f} {m["t"]:7.0f} {m["bumps"]:6.1f}')
    overlap = s['lo'] <= r['hi'] and r['lo'] <= s['hi']
    print('the two Wilson intervals ' + ('overlap' if overlap else 'do not overlap'))
    if a.cpts:
        show('real', json.load(open(a.cpts[1])), json.load(open(a.cpts[0])))
    if a.odom:
        o = list(csv.DictReader(open(a.odom)))
        d = [float(x['odom_err']) for x in o if x['mode'] == 'drive']
        mo = [float(x['mouse_err']) for x in o if x['mode'] == 'drive' and x['mouse_err'] not in ('', 'nan')]
        y = [float(x['imu_err_deg']) for x in o if x['mode'] == 'turn']
        print(f'odometry: {len(d)} drives of 1 m, /odom error mean {np.mean(d) if d else np.nan:+.3f} m, /mouse '
              f'{np.mean(mo) if mo else np.nan:+.3f} m; {len(y)} turns, IMU error {np.mean(y) if y else np.nan:+.2f} deg')
    if a.latex:
        os.makedirs(os.path.dirname(a.latex) or '.', exist_ok=True)
        with open(a.latex, 'w') as f:
            f.write('\\begin{tabular}{lrrrrr}\n\\hline\n & Success & 95\\% Wilson & Stop error (m) & Time (s) & '
                    'Bumps \\\\\n\\hline\n')
            for name, m in (('Simulated', s), ('Real', r)):
                f.write(f'{name} & {m["k"]}/{m["n"]} & {100 * m["lo"]:.0f}--{100 * m["hi"]:.0f}\\% & {m["err"]:.2f} & '
                        f'{m["t"]:.0f} & {m["bumps"]:.1f} \\\\\n')
            f.write('\\hline\n\\end{tabular}\n')
        print('->', a.latex)


if __name__ == '__main__':
    main()
