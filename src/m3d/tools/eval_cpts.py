"""Compare labelings of the evidence windows (label_windows.py vs label_windows_updated.py, ...) by how well the CPTs
learned from them classify held-out windows.

    python3 tools/eval_cpts.py logs/sim_labeled.csv logs/sim_labeled_updated.csv [--names reference updated]
                               [--test-k 8 9]

The windows of each CSV are split by trial: the trials whose start index k is in --test-k (default 8 and 9: 8 of the
40 trials, two per world) are held out, the others train. For each CSV, the feature network's CPTs are learned from its
training rows with learn_cpts.learn (the same counting and smoothing as tools/learn_cpts.py), then every set of CPTs
(the starting ones and each learned set) is scored on the same held-out windows:

  A  windows without a bump. Both labelings give these the same label (the map class at the true pose), so this is a
     like-for-like test: the change should not make them worse.
  B  windows with a bump. Their label is what the labelings disagree on, so no single 'truth' exists: the table shows
     how each set of CPTs classifies them, and the log-loss under each CSV's labels.
  C  all held-out windows, under each CSV's labels.

Measures: accuracy, balanced accuracy (the mean of the per-class recalls; 'none' is about 95% of the windows, so plain
accuracy hardly moves), the recall of each class, and the log-loss (mean -ln P(true class | evidence); lower is
better). The posterior is the feature network's: P(C | E) proportional to P(C) P(E_hit | C) P(E_multi | C) P(E_bump | C).

--uniform-prior scores with P(C) = 1/3 instead of each set's prior. That is how the particle filter uses the network:
it weighs each particle by sum_C P(C | map) P(C | E) / P(C), so the prior cancels and only P(E | C) matters there. With
the learned prior ('none' about 0.94), plain classification mostly measures the prior; with a uniform one it measures
what the evidence itself says.
"""
import argparse
import contextlib
import csv
import io
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from learn_cpts import C, START, learn                                                  # noqa: E402

NAMES = ('flat', 'leg', 'none')


def trial_k(log):
    """room206_v1_3.log -> 3"""
    m = re.search(r'_(\d+)\.log$', log)
    return int(m.group(1)) if m else None


UNIFORM = False                 # --uniform-prior


def posterior(cpt, eh, em, eb):
    prior = np.ones(3) / 3 if UNIFORM else np.array(cpt['prior_c'])
    p = prior * np.array(cpt['p_hit'])[:, eh]
    pm, pb = np.array(cpt['p_multi']), np.array(cpt['p_bump'])
    p = p * (pm if em else 1 - pm) * (pb if eb else 1 - pb)
    return p / p.sum()


def score(cpt, rows, field='label'):
    """accuracy, balanced accuracy, per-class recall, log-loss and the predicted classes, on rows labeled in field."""
    rows = [r for r in rows if r[field]]
    if not rows:
        return None
    conf = np.zeros((3, 3), int)                        # [true, predicted]
    ll = 0.0
    for r in rows:
        q = posterior(cpt, int(r['e_hit']), int(r['e_multi']), int(r['e_bump']))
        t = C[r[field]]
        conf[t, int(np.argmax(q))] += 1
        ll -= math.log(max(q[t], 1e-12))
    n_true = conf.sum(1)
    recall = [conf[i, i] / n_true[i] if n_true[i] else float('nan') for i in range(3)]
    present = [x for x in recall if not math.isnan(x)]
    return dict(n=len(rows), acc=np.trace(conf) / len(rows), bal=float(np.mean(present)), recall=recall,
                ll=ll / len(rows), pred=conf.sum(0))


def fmt(s):
    rec = ' '.join('  -  ' if math.isnan(x) else f'{x:5.3f}' for x in s['recall'])
    return f'{s["n"]:6d}  {s["acc"]:5.3f}  {s["bal"]:5.3f}  {rec}  {s["ll"]:6.3f}'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('labeled', nargs='+', help='labeled CSVs of label_windows*.py, made from the same logs')
    ap.add_argument('--names', nargs='+', help='a short name per CSV (default: the file names)')
    ap.add_argument('--test-k', nargs='+', type=int, default=[8, 9], help='start indices k held out for the test')
    ap.add_argument('--uniform-prior', action='store_true', help='score with P(C) = 1/3, as the filter uses the network')
    a = ap.parse_args()
    global UNIFORM
    UNIFORM = a.uniform_prior
    names = a.names or [os.path.splitext(os.path.basename(p))[0] for p in a.labeled]
    if len(names) != len(a.labeled):
        sys.exit('--names needs one name per CSV')

    data = {}
    for name, path in zip(names, a.labeled):
        rows = list(csv.DictReader(open(path)))
        win = [r for r in rows if r['kind'] == 'win']
        test = [r for r in win if trial_k(r['log']) in a.test_k]
        train = [r for r in rows if trial_k(r['log']) not in a.test_k]
        with contextlib.redirect_stdout(io.StringIO()):         # learn() complains about the door network: not used
            cpt = learn(train)
        data[name] = dict(test=test, cpt=cpt, n_train=cpt['n_windows'])
    cpts = {'starting': START} | {f'learned:{n}': d['cpt'] for n, d in data.items()}

    print(f'prior used for scoring: {"uniform (1/3 each)" if UNIFORM else "each set of CPTs its own"}')
    print(f'held out: trials k in {a.test_k}; training windows: '
          + ', '.join(f'{n} {d["n_train"]}' for n, d in data.items()))
    print('\nthe CPTs (rows flat, leg, none)')
    for cn, c in cpts.items():
        print(f'  {cn:28s} prior {np.round(c["prior_c"], 3)}  p_bump {np.round(c["p_bump"], 3)}  '
              f'p_multi {np.round(c["p_multi"], 3)}')

    head = f'  {"CPTs":28s} {"n":>6s}  {"acc":>5s}  {"bal":>5s}  {"flat":>5s} {"leg":>5s} {"none":>5s}  {"logloss":>6s}'
    first = names[0]
    nobump = [r for r in data[first]['test'] if r['e_bump'] == '0']
    print(f'\nA. held-out windows without a bump (same labels in every CSV): recall per class')
    print(head)
    for cn, c in cpts.items():
        print(f'  {cn:28s} ' + fmt(score(c, nobump)))

    # bump windows: those of the CSV with the most of them (a labeling that drops none of them)
    bumps = {n: [r for r in d['test'] if r['e_bump'] == '1'] for n, d in data.items()}
    widest = max(bumps, key=lambda n: len(bumps[n]))
    print(f'\nB. held-out windows with a bump ({len(bumps[widest])} in {widest}): how each set of CPTs classifies them')
    print(f'  {"CPTs":28s} {"flat":>6s} {"leg":>6s} {"none":>6s}   mean P(leg)')
    for cn, c in cpts.items():
        q = np.array([posterior(c, int(r['e_hit']), int(r['e_multi']), 1) for r in bumps[widest]])
        pred = np.bincount(q.argmax(1), minlength=3) if len(q) else np.zeros(3, int)
        print(f'  {cn:28s} {pred[0]:6d} {pred[1]:6d} {pred[2]:6d}   {q[:, 1].mean() if len(q) else float("nan"):.3f}')
    for n in names:
        print(f'  log-loss under the labels of {n}:')
        for cn, c in cpts.items():
            s = score(c, bumps[n])
            print(f'    {cn:26s} {s["ll"]:.3f} (n {s["n"]})' if s else f'    {cn:26s} -')

    print('\nC. all held-out windows, under the labels of each CSV')
    for n in names:
        print(f' labels of {n}')
        print(head)
        for cn, c in cpts.items():
            print(f'  {cn:28s} ' + fmt(score(c, data[n]['test'])))


if __name__ == '__main__':
    main()
