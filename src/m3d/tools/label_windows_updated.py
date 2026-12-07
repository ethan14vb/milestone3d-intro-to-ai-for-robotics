# ----- [Step 2] label_windows.py: training rows of both networks from the evidence windows and door events of mission logs -----
"""Turn the mission logs into the labeled rows from which learn_cpts.py learns the CPTs of both networks. Two kinds of
row are written:

    window      an evidence window: the IR samples gathered over one short stretch of driving (0.1 m driven or
                0.35 rad turned, one WIN line of the log). It has nothing to do with the windows of the room. One row
                per IR group (L, F, R) and window, labeled flat, leg or none, for the feature network.
    door event  one scoring of the door network at a wall end (one DOORNET line), labeled door when the robot was
                really at the physical door of room 206 and other otherwise (a chair or table end), for the door
                network.

    python3 tools/label_windows.py logs/room206_v*.log -o logs/sim_labeled.csv           # simulation: label from gt
    python3 tools/label_windows.py logs/real_1.log ... -o logs/real_labeled.csv --suggest   # real: Step 9

Simulation: the label of an evidence window is the class that the map predicts at the true pose (gt) on the group's side; a
window whose feature lies two cells away (at the edge of IR range, class FAR) is ambiguous and left out. A door event
is labeled door when the true pose is beside the physical door (y within its opening, x < 0.8), otherwise other.
Real robot (--suggest): there is no gt, so the label is suggested from the belief mean and written to the column
'suggest'; the column 'label' is left empty, to be filled from the video and the tape marks. learn_cpts.py uses
'label' when it is filled and skips the row otherwise."""
import argparse
import csv
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'provided'))
from room206 import GridMap, FAR                                                    # noqa: E402

GROUP_DIR = {'L': math.pi / 2, 'F': 0.0, 'R': -math.pi / 2}
NAMES = ('flat', 'leg', 'none')
DOOR_Y = (10.2, 11.1)          # the door's opening (site.yaml)
FIELDS = ['log', 't', 'kind', 'group', 'e_hit', 'e_multi', 'e_bump', 'a', 'g', 'f', 'k', 'suggest', 'label']


def rows_of(path, m, suggest):
    for line in open(path, errors='replace'):
        if line.startswith('WIN '):
            w = json.loads(line[4:])
            pose = w['est'] if suggest else w['gt']
            if pose is None:
                continue
            for s, (eh, em, eb) in w['ev'].items():
                c = int(m.class_at(pose[0], pose[1], w['th'] + GROUP_DIR[s]))
                lab = '' if c >= FAR else NAMES[c]
                if eb and lab != 'flat':
                    lab = 'leg'
                if not suggest and not lab:
                    continue
                yield dict(log=os.path.basename(path), t=w['t'], kind='win', group=s, e_hit=eh, e_multi=em,
                           e_bump=eb, suggest=lab if suggest else '', label='' if suggest else lab)
        elif 'DOORNET' in line:
            d = re.search(r'run=([\d.]+) gap=([\d.]+) front=(\w+) legs=(\w+)', line)
            pose = re.search(r'gt=\(([-\d.]+),([-\d.]+)\)', line)
            if suggest:
                pose = re.search(r'P\(near door\)=([\d.]+)', line)
                lab = 'door' if float(pose.group(1)) >= 0.5 else 'other'
            elif pose:
                x, y = float(pose.group(1)), float(pose.group(2))
                lab = 'door' if DOOR_Y[0] - 0.3 <= y <= DOOR_Y[1] and x < 0.8 else 'other'
            else:
                continue
            gap = float(d.group(2))
            ts = re.search(r'\[\s*([\d.]+)\]', line)        # [  12.3] on the console; [recorded] from replay.py
            yield dict(log=os.path.basename(path), t=ts.group(1) if ts else '', kind='door',
                       a=int(float(d.group(1)) >= 0.3), g=0 if gap < 0.5 else (1 if gap <= 1.1 else 2),
                       f=int(d.group(3) == 'True'), k=int(d.group(4) == 'True'),
                       suggest=lab if suggest else '', label='' if suggest else lab)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('logs', nargs='+')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--map', default='worlds/map206_labels.csv')
    ap.add_argument('--suggest', action='store_true', help='real logs: suggest labels from the belief')
    a = ap.parse_args()
    m = GridMap(a.map)
    n = 0
    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        for p in a.logs:
            for r in rows_of(p, m, a.suggest):
                w.writerow(r)
                n += 1
    print(f'{n} rows -> {a.out}')


if __name__ == '__main__':
    main()
