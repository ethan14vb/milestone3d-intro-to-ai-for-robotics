#!/bin/bash
# Step 11: simulation versus reality.
#   ./step11.sh    the simulated against the real trials, and the two sets of CPTs
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step11.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
ros() { docker run --rm -i -v "$PWD:/m3d" -w /m3d "$IMG" bash -c 'source /opt/ros/jazzy/setup.bash && exec bash -s'; }

for f in logs/sim_trials.csv logs/real_trials.csv logs/cpts_sim.json logs/cpts_real.json; do
  [ -f "$f" ] || { echo "$f is missing (Steps 2, 5, 9 and 10 make these)"; exit 1; }
done
ros <<'EOF' 2>&1 | logged
python3 tools/compare.py logs/sim_trials.csv logs/real_trials.csv --cpts \
logs/cpts_sim.json logs/cpts_real.json
EOF
# the success rates with their Wilson intervals (and whether they overlap), stop error, time and bumps,
# and the CPTs of simulation and reality next to each other
