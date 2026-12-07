 
python3 -c "
import sys; sys.path.insert(0, 'm3d')
from mission import feature_posterior, door_posterior
# E_hit: 0 none, 1 some, 2 most
for e in [(2, 1, 0), (1, 0, 0), (0, 0, 1), (0, 0, 0)]:
    print('feature', e, feature_posterior(*e).round(3))
# G: 0 below 0.5 m, 1 for 0.5-1.1 m, 2 above 1.1 m
for e in [(1, 1, 1, 0), (1, 0, 0, 1), (0, 1, 1, 0)]:
    print('door', e, round(door_posterior(*e), 3))"
python3 -c "
import sys; sys.path.insert(0, 'm3d')
from mission import ir_range, window_evidence
print([None if r is None else round(r, 3) for r in (ir_range('front_center_left', i) for i in (3500, 149, 50, 15))])
w = [{'front_left': 0.10, 'front_center_left': 0.12}] * 6 + [{'front_left': 0.15}] * 4
print(window_evidence(w, {'R'}))"
# [-0.0, 0.115, 0.155, None]: Equation 2 inverted, and no return below I_min
# L: (0, 0, 0); F: (2, 1, 0), returns in all samples, two at once in 6 of 10; R: (0, 0, 1), the bump only
 
# on the logs of the simulated trials
# one line per evidence window: a few hundred per trial
grep -c '^WIN ' logs/room206_v1_3.log
# each door event: run, gap, front, legs, P(door), true position
grep DOORNET logs/room206_v1_3.log
python3 tools/label_windows.py logs/room206_v*.log -o logs/sim_labeled.csv
python3 tools/learn_cpts.py logs/sim_labeled.csv -o logs/cpts_sim.json
# the learned CPTs next to the starting ones; '<--' marks a difference of 0.15 or more
# the door network is learned only from events of both labels (door and other). A normal trial checks the
# door only when P(near door) >= 0.3 (--door-trigger), so its events are nearly all 'door'. For training
# events, run trials in learning mode: a check at every wall end on the west wall and every 20 s, logged
# as 'DOORNET ... learn' without moving the belief:
# docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" air-robotics:create3 /m3d/sim/in_sim.sh \
# room206_v1 7.867 8.882 3.1120 python3 /m3d/trial.py room206_v1 1 /m3d/logs/learn/learn.csv \
# --learn-door 20 --timeout 300
# python3 tools/label_windows.py logs/learn/room206_v*.log -o logs/learn_labeled.csv
# (the reference trial: STOP door, 1 door and 4 other events; one such trial learns both networks)
python3 -c "
import sys; sys.path.insert(0, 'm3d')
import mission as M
M.load_cpts('logs/cpts_sim.json')
for e in [(2, 1, 0), (1, 0, 0), (0, 0, 1), (0, 0, 0)]:
    print('feature', e, M.feature_posterior(*e).round(3))"
# the table's evidence with the learned CPTs; on the reference logs 0.999, 0.001, 0.000 for a wall, and
# 0.017, 0.117, 0.866 for 'some' (the learned prior of none is 0.98: most windows see nothing)
