#!/bin/bash
# Step 10: the real trials (at least 10), with DOMAIN, STAMPED and R_REF set in robot.env.
#   ./step10.sh run K                         trial K: the bag logs/real_K records in a side window, the mission
#                                             runs here; after STOP or TIMEOUT, Ctrl+C (the bag closes by itself)
#   ./step10.sh check K STOP_ERR "PLACEMENT"  after the trial: the bag, one row of logs/real_trials.csv, the
#                                             belief along the real route; the photo is photos/real_K.jpg
#                                             e.g. ./step10.sh check 4 0.12 "0.06 m, 3 deg"
# Before each session: battery at 0.8 or more (./step08.sh shell, then ros2 topic echo /battery_state --once),
# undock. Trials 1-3 from the mark, the others with a measured placement error (up to 10 cm, 5 degrees).
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step10.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
WS=$(cd ../.. && pwd)
source ./robot.env
ROS='source /opt/ros/jazzy/setup.bash && { [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; };'
cleanup() {
  docker exec m3d_robot pkill -INT -f 'ros2 bag record' >/dev/null 2>&1 && sleep 3   # close the bag cleanly
  docker stop -t 3 m3d_robot >/dev/null 2>&1
  docker run --rm -v "$PWD:/m3d" "$IMG" chown -R "$(id -u):$(id -g)" /m3d/logs >/dev/null 2>&1
}
trap cleanup EXIT
K=$2

case "$1" in
  run)
    [ -n "$K" ] || { echo "usage: ./step10.sh run K"; exit 1; }
    for v in DOMAIN R_REF; do [ -n "${!v}" ] || { echo "set $v in robot.env first"; exit 1; }; done
    [ -e "logs/real_$K" ] && { echo "logs/real_$K exists already: choose another K"; exit 1; }
    docker run -d --rm --init --name m3d_robot --net=host -e ROS_DOMAIN_ID="$DOMAIN" \
      -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -v "$WS:/ws" -w /ws/src/m3d "$IMG" sleep infinity >/dev/null
    # terminal 1: the bag
    gnome-terminal --title="bag real_$K" -- docker exec -it m3d_robot bash -c "$ROS ros2 bag record -o logs/real_$K \
      /ir_intensity /hazard_detection /imu /odom /mouse /cmd_vel /m3d/status"
    sleep 3
    echo "place the robot, start the video, then press Enter"; read -r
    # terminal 2: the mission; a team member walks beside the robot and lifts it if it heads for a person or a bag
    docker exec -it m3d_robot bash -c "$ROS ros2 run m3d mission --calib logs/ir_calib.json --r-ref $R_REF \
      --ros-args -p use_sim_time:=false -p stamped:=$STAMPED"
    echo "record: outcome, time, bumps, P(door) at the stop, a photo of the chairs from the door (photos/real_$K.jpg),"
    echo "and the stop error by tape from the robot's center to the middle of the doorway; then ./step10.sh check $K ..."
    ;;
  check)
    [ -n "$4" ] || { echo "usage: ./step10.sh check K STOP_ERR \"PLACEMENT\""; exit 1; }
    docker run --rm -i -v "$WS:/ws" -w /ws/src/m3d "$IMG" bash -c "$ROS exec bash -s" <<EOF 2>&1 | logged
# every topic of terminal 1, each with a nonzero message count
ros2 bag info logs/real_$K
python3 tools/real_trial.py $K --stop-err $3 --placement "$4" --photo \
photos/real_$K.jpg
# the outcome, time and bumps from the bag, with your measurements -> one row of logs/real_trials.csv
python3 tools/replay.py logs/real_$K -o logs/replay_$K --calib logs/ir_calib.json
# the belief mean and its RMS radius along the real route (logs/replay_$K.png)
EOF
    ;;
  *) sed -n '2,10p' "$0"; exit 1 ;;
esac
