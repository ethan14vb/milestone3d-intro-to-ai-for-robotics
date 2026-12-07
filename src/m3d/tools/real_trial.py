# ----- [Step 10] real_trial.py: one row of logs/real_trials.csv from the bag and the tape -----
"""After each real trial: read logs/real_<k> (the bag of terminal 1) for the outcome, the time, the bumps and P(door)
at the stop, add what was measured by hand, and append the row to logs/real_trials.csv.

    python3 tools/real_trial.py 4 --stop-err 0.12 --placement "0.06 m, 3 deg" --photo photos/real_4.jpg \\
        [--lifted "headed for a bag"] [--notes "..."]

success = STOP in the doorway (stop error <= 0.35 m by tape) and not lifted, as in simulation."""
import argparse
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag import read                                                               # noqa: E402

FIELDS = ['k', 'result', 'success', 'stop_err', 't', 'bumps', 'p_door', 'plans', 'placement', 'lifted', 'photo',
          'video', 'notes']


def summarize(path):
    status, bumps, bumping, t_move, t_end = [], 0, False, None, None
    for t, topic, m in read(path, {'/m3d/status', '/hazard_detection', '/cmd_vel'}):
        if topic == '/m3d/status':
            status.append(m.data)
            if m.data.startswith(('STOP', 'TIMEOUT', 'ABORT')):
                t_end = t
        elif topic == '/hazard_detection':
            b = any(d.type == d.BUMP for d in m.detections)
            bumps += b and not bumping                      # rising edges, as trial.py counts them
            bumping = b
        elif t_move is None:
            tw = m.twist if hasattr(m, 'twist') else m          # TwistStamped or Twist
            if abs(tw.linear.x) > 1e-3 or abs(tw.angular.z) > 1e-3:
                t_move = t
    end = [s for s in status if s.startswith(('STOP', 'TIMEOUT', 'ABORT'))]
    door = [s for s in status if s.startswith('DOORNET')]
    return dict(result=end[-1].split(' est')[0] if end else 'NO_RESULT',
                t=round(t_end - t_move, 1) if t_end and t_move else '',
                bumps=int(bumps), p_door=door[-1].split('P(door)=')[1].split()[0] if door else '',
                plans=end[-1].split('plans=')[1] if end and 'plans=' in end[-1] else '')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('k', type=int)
    ap.add_argument('--bag')
    ap.add_argument('--stop-err', type=float, required=True, help='tape: robot center to the doorway middle (m)')
    ap.add_argument('--placement', default='mark', help='measured placement error, e.g. "0.06 m, 3 deg"')
    ap.add_argument('--lifted', default='', help='why the robot was lifted (the trial then counts as a failure)')
    ap.add_argument('--photo', default='')
    ap.add_argument('--notes', default='')
    ap.add_argument('--out', default='logs/real_trials.csv')
    a = ap.parse_args()
    row = summarize(a.bag or f'logs/real_{a.k}')
    row.update(k=a.k, stop_err=a.stop_err, placement=a.placement, lifted=a.lifted, photo=a.photo,
               video=f'video/real_{a.k}.mp4', notes=a.notes,
               success=int(row['result'].startswith('STOP') and a.stop_err <= 0.35 and not a.lifted))
    new = not os.path.exists(a.out)
    with open(a.out, 'a', newline='') as f:
        w = csv.DictWriter(f, FIELDS)
        if new:
            w.writeheader()
        w.writerow(row)
    print(row)


if __name__ == '__main__':
    main()
