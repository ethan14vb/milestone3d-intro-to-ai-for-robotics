#!/bin/bash
# Step 5: the simulated trials (each trial in its own headless container).
#   ./step05.sh                       the 40 trials not yet in logs/sim_trials.csv (at most 2 at a time), then the plot
#   ./step05.sh all -- --seed 1       the same; the arguments after -- go to the mission
#   ./step05.sh one [world k] [-- mission args]   one trial, a row of worlds/starts.csv (default room206_v1 1), then the plot
#   ./step05.sh plot                  the plot and the measures only
#   OUT=logs/variant1/sim_trials.csv ./step05.sh ...   another results CSV; the trial logs and the plot go next to it
#                                     (default logs/sim_trials.csv, the baseline). Mission paths inside the container
#                                     start with /m3d/, e.g. -- --cpts /m3d/logs/cpts_sim_updated.json
# A full run takes hours: about 40 trials x up to 10 min of simulated time, 2 at a time.
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step05.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
ros() { docker run --rm -i -v "$PWD:/m3d" -w /m3d "$IMG" bash -c 'source /opt/ros/jazzy/setup.bash && exec bash -s'; }
own() { docker run --rm -v "$PWD:/m3d" "$IMG" chown -R "$(id -u):$(id -g)" /m3d/logs >/dev/null 2>&1; }
trap own EXIT
MODE=${1:-all}
OUT=${OUT:-logs/sim_trials.csv}                    # the results CSV; logs and plot next to it

case "$MODE" in
  all)
    shift
    # all 40 trials (from src/m3d): one container per world and row of starts.csv, at most 2 at a time;
    # --skip-done reruns only the rows missing from the CSV, so an interrupted run can be resumed
    python3 trials.py --skip-done --out "$OUT" "$@"  # -> $OUT
    ;;
  one)
    W=${2:-room206_v1} K=${3:-1}
    shift; [ $# -gt 0 ] && [ "$1" != -- ] && shift; [ $# -gt 0 ] && [ "$1" != -- ] && shift; [ "$1" = -- ] && shift
    # one trial; a row of starts.csv gives world, x, y, yaw
    read -r X Y YAW < <(awk -F, -v w="$W" -v k="$K" \
      'NR==1{for(i=1;i<=NF;i++)c[$i]=i; next} $c["world"]==w && $c["k"]==k {print $c["x"], $c["y"], $c["yaw"]}' worlds/starts.csv)
    [ -z "$X" ] && { echo "no row $W $K in worlds/starts.csv"; exit 1; }
    docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" "$IMG" \
    /m3d/sim/in_sim.sh "$W" "$X" "$Y" "$YAW" python3 /m3d/trial.py \
    "$W" "$K" "/m3d/$OUT" "$@"
    ;;
  plot) ;;
  *) sed -n '2,10p' "$0"; exit 1 ;;
esac

echo "results: $OUT" | logged
ros <<EOF 2>&1 | logged
python3 tools/plot_trials.py $OUT -o ${OUT%.csv}.png
EOF
# the true paths over the map, one panel per world (green: STOP in the doorway, red: failure), and the
# table of the trials with the success rate, its 95% Wilson interval, the median stop error and time,
# and the mean number of bumps
