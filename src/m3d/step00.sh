#!/bin/bash
# Step 0: compare your tape measurements (worlds/site_measured.yaml) with the worlds (worlds/site.yaml).
#   ./step00.sh
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d, wherever the script is started from
mkdir -p logs/check
LOG=logs/check/step00.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
# ros: run the commands given on stdin in a throwaway container, ROS sourced, in /m3d (= src/m3d)
ros() { docker run --rm -i -v "$PWD:/m3d" -w /m3d "$IMG" bash -c 'source /opt/ros/jazzy/setup.bash && exec bash -s'; }

if cmp -s worlds/site.yaml worlds/site_measured.yaml; then
  echo "worlds/site_measured.yaml is still a copy of site.yaml: put your tape measurements in it first"
  exit 1
fi

ros <<'EOF' 2>&1 | logged
python3 tools/site_diff.py worlds/site.yaml worlds/site_measured.yaml
# each measured number next to site.yaml; a difference of one map cell (0.2 m) or more is flagged
EOF
