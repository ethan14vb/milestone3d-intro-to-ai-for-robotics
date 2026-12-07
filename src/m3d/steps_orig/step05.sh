# all 40 trials (from src/m3d): one container per world and row of starts.csv, at most 2 at a time
python3 trials.py # -> logs/sim_trials.csv
# rerun only the rows missing from the CSV
python3 trials.py --skip-done
# the arguments after -- go to the mission
python3 trials.py -- --seed 1
# one trial; a row of starts.csv gives world, x, y, yaw
docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" air-robotics:create3 \
/m3d/sim/in_sim.sh room206_v1 7.867 8.882 3.1120 python3 /m3d/trial.py \
room206_v1 1 /m3d/logs/sim_trials.csv

python3 tools/plot_trials.py logs/sim_trials.csv -o logs/sim_trials.png
# the true paths over the map, one panel per world (green: STOP in the doorway, red: failure), and the
# table of the trials with the success rate, its 95% Wilson interval, the median stop error and time,
# and the mean number of bumps
