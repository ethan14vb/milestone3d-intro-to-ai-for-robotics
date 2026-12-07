#!/bin/bash
# Step 3: localization on the known map.
#   ./step03.sh          A: the filter library alone, then your model of the room on three pieces of evidence
#                        C: if trial logs exist (Step 5), the calibration of the belief over all trials
#   ./step03.sh trial    B: one trial that saves the particles every 2 m (up to 10 min), and its belief plot
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step03.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
ros() { docker run --rm -i -v "$PWD:/m3d" -w /m3d "$IMG" bash -c 'source /opt/ros/jazzy/setup.bash && exec bash -s'; }
own() { docker run --rm -v "$PWD:/m3d" "$IMG" chown -R "$(id -u):$(id -g)" /m3d/logs >/dev/null 2>&1; }
trap own EXIT

if [ "$1" = trial ]; then
  # ----- B: one trial with the particles saved every 2 m, and its plot -----
  docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" "$IMG" \
  /m3d/sim/in_sim.sh room206_v1 7.968 8.887 3.2315 python3 /m3d/trial.py \
  room206_v1 3 /m3d/logs/check/trials.csv \
  --dump-particles /m3d/logs/check/p_v1_3
  ros <<'EOF' 2>&1 | logged
python3 tools/belief_check.py logs/check/room206_v1_3.log --route --particles \
logs/check/p_v1_3 \
-o logs/check/belief_v1_3.png
EOF
  # left: the error |mean - true pose| and twice the RMS radius along the trial; the error grows where no
  # sensor is in range, and should stay under the dashed line most of the time (this start is 5 deg off
  # the assumed west: in the reference, the error reaches 0.54 m on the way south, along the dashed line,
  # and falls to 0.1 m once the west wall is followed)
  # right: the particles, the true pose (+) and the mean (x) every 2 m
  exit 0
fi

# ----- A: the library alone, then the room's model -----
ros <<'EOF' 2>&1 | logged
python3 provided/examples/corridor.py | tail -1
python3 -c "
import sys; sys.path[:0] = ['m3d', 'provided']
import numpy as np
from mission import GridMap, ParticleFilter, Room206Filter
m = GridMap('worlds/map206_labels.csv')
r = np.random.default_rng(0)
pf = ParticleFilter(Room206Filter(m, np.zeros_like(m.occ), (-0.075, 10.65)),
{'x': r.uniform(0.2, 0.7, 1000), 'y': r.uniform(8.6, 9.6, 1000), 'b': np.zeros(1000)}, rng=r)
print('before', np.round(pf.mean('x', 'y'), 3), round(pf.spread('x', 'y'), 3))
# heading north, the west wall 0.33 m from the center
pf.update(('range', 'L', 0.33, np.pi / 2))
print('range ', np.round(pf.mean('x', 'y'), 3), round(pf.spread('x', 'y'), 3))
pf.predict((0.5, np.pi / 2)) # 0.5 m north
print('moved ', np.round(pf.mean('x', 'y'), 3), round(pf.spread('x', 'y'), 3))
# P(near the door), before and after the door network
near = lambda: round(pf.mass(pf.model.near_door(pf.P)), 3)
print('door ', near(), pf.update(('door', 0.95)), near())"
EOF
# step 40 true x = 8.94 estimate = 8.64 spread = 0.14 ESS = 1911.6 (the library alone)
# before [0.458 9.081] 0.328
# range [0.358 9.066] 0.308 x moves to about the wall range (0.33 m)
# moved [0.358 9.566] 0.309 0.5 m north
# door 0.34 True 0.973
# P(door) = 0.95 moves the belief to the region from which the door is seen

# ----- C: the calibration over all trials -----
if ! ls logs/room206_v*.log >/dev/null 2>&1; then
  echo "C skipped: no trial logs yet (logs/room206_v*.log); run the trials of Step 5 (./step05.sh) first"
  exit 0
fi
ros <<'EOF' 2>&1 | logged
python3 tools/belief_check.py logs/room206_v*.log
EOF
# all trials: the median error, and the share of samples whose error exceeds twice the radius
# (calibrated: about 2%; the reference: median 0.10 m, 2.7% of 8860 samples). One trial alone can be far
# from 2%: the reference trial above has about a quarter of its samples over the line
