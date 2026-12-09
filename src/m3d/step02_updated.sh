#!/bin/bash
# Step 2: the feature and door networks.
#   ./step02.sh               A: the two networks on the evidence of the table (starting CPTs)
#                             B: if trial logs exist (Step 5), label them and learn the CPTs
#   ./step02.sh learn-door    one trial in learning mode (door events of both labels, about 5 min), then A and B
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step02.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
ros() { docker run --rm -i -v "$PWD:/m3d" -w /m3d "$IMG" bash -c 'source /opt/ros/jazzy/setup.bash && exec bash -s'; }
# files the containers write belong to root: give logs/ back to you at the end
own() { docker run --rm -v "$PWD:/m3d" "$IMG" chown -R "$(id -u):$(id -g)" /m3d/logs >/dev/null 2>&1; }
trap own EXIT

if [ "$1" = learn-door ]; then
  # learning mode: a check at every wall end on the west wall and every 20 s, logged as 'DOORNET ... learn'
  # without moving the belief (the reference trial: STOP door, 1 door and 4 other events)
  mkdir -p logs/learn
  docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" "$IMG" /m3d/sim/in_sim.sh \
  room206_v1 7.867 8.882 3.1120 python3 /m3d/trial.py room206_v1 1 /m3d/logs/learn/learn.csv \
  --learn-door 20 --timeout 300
fi

# ----- A: the networks with the starting CPTs -----
ros <<'EOF' 2>&1 | logged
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
EOF
# feature 0.993 0.006 0.000 / 0.234 0.491 0.276 / 0.026 0.643 0.330 / 0.007 0.044 0.950; door 0.942 / 0.001 / 0.461
# [-0.0, 0.115, 0.155, None]: Equation 2 inverted, and no return below I_min
# L: (0, 0, 0); F: (2, 1, 0), returns in all samples, two at once in 6 of 10; R: (0, 0, 1), the bump only

# ----- B: learn the CPTs from the logs of the simulated trials -----
if ! ls logs/room206_v*.log >/dev/null 2>&1; then
  echo "B skipped: no trial logs yet (logs/room206_v*.log); run the trials of Step 5 (./step05.sh) first"
  exit 0
fi
ros <<'EOF' 2>&1 | logged
# one line per evidence window: a few hundred per trial
grep -c '^WIN ' logs/room206_v1_3.log
# each door event: run, gap, front, legs, P(door), true position
grep DOORNET logs/room206_v1_3.log
# the windows of all trials, and the door events of the learning-mode trials if there are any (the door network
# is learned only from events of both labels, door and other; normal trials give nearly all 'door')
python3 tools/label_windows_updated.py logs/room206_v*.log $(ls logs/learn/room206_v*.log 2>/dev/null) -o logs/sim_labeled_updated.csv
# [team] the updated labels, learned with the starting CPTs as a prior worth 20 observations per row (Bayesian
# estimation: the door network has only 4 'other' events). Written to its own file: logs/cpts_sim.json is the baseline
python3 tools/learn_cpts.py logs/sim_labeled_updated.csv -o logs/cpts_sim_updated.json --prior-strength 20 \
--compare logs/cpts_sim.json
# the learned CPTs next to the baseline's learned CPTs; '<--' marks a difference of 0.15 or more
# held-out comparison of the two labelings (train on trials k = 0-7, test on k = 8, 9): with each set's own prior,
# and with a uniform prior (how the particle filter uses the network)
python3 tools/eval_cpts.py logs/sim_labeled.csv logs/sim_labeled_updated.csv --names reference updated
python3 tools/eval_cpts.py logs/sim_labeled.csv logs/sim_labeled_updated.csv --names reference updated --uniform-prior
python3 -c "
import sys; sys.path.insert(0, 'm3d')
import mission as M
M.load_cpts('logs/cpts_sim_updated.json')
for e in [(2, 1, 0), (1, 0, 0), (0, 0, 1), (0, 0, 0)]:
    print('feature', e, M.feature_posterior(*e).round(3))"
EOF
# the table's evidence with the learned CPTs; on the reference logs 0.999, 0.001, 0.000 for a wall, and
# 0.017, 0.117, 0.866 for 'some' (the learned prior of none is 0.98: most windows see nothing)
