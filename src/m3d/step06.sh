#!/bin/bash
# Step 6: preparation for the first robot session.
#   ./step06.sh             the safety test in simulation (about 2 min) -> logs/check/step06.txt
#   ./step06.sh talker      6a network check, machine 1 (DOMAIN from robot.env); Ctrl+C to stop
#   ./step06.sh listener    6a network check, machine 2: must print "I heard: [Hello World: n]"
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step06.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
source ./robot.env
own() { docker run --rm -v "$PWD:/m3d" "$IMG" chown -R "$(id -u):$(id -g)" /m3d/logs >/dev/null 2>&1; }
trap own EXIT

case "${1:-safety}" in
  talker|listener)
    [ -n "$DOMAIN" ] || { echo "set DOMAIN (your team number, 0-101) in robot.env first"; exit 1; }
    # the same ROS_DOMAIN_ID on both machines; Fast DDS, the RMW set on the robot in Step 7a. --net=host puts the
    # container directly on the Wi-Fi network (needed for DDS discovery)
    docker run --rm -it --net=host -e ROS_DOMAIN_ID="$DOMAIN" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp "$IMG" \
      bash -c "source /opt/ros/jazzy/setup.bash && ros2 run demo_nodes_cpp $1" 2>&1 | logged
    ;;
  safety)
    docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" "$IMG" \
    /m3d/sim/in_sim.sh room206_v0 7.9 8.9 3.1416 \
    python3 /m3d/tools/safety_test.py 2>&1 | logged | grep -E 'PASS|FAIL'
    # (the assignment writes the file with > and greps it; here the full output is appended under a header and
    # only the PASS/FAIL lines are shown)
    # PASS stale: stops within 1 s / stays stopped / drives on after the sensor returns
    # PASS Ctrl-C: last command is zero / robot stops within 1 s
    # PASS limits: max |v| = 0.150 <= 0.2, max |w| = 1.000 <= 1.2 (179 commands in the reference)
    # ALL PASS
    ;;
  *) sed -n '2,5p' "$0"; exit 1 ;;
esac
