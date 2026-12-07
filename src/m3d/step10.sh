# every topic of terminal 1, each with a nonzero message count
ros2 bag info logs/real_4
python3 tools/real_trial.py 4 --stop-err 0.12 --placement "0.06 m, 3 deg" --photo \
photos/real_4.jpg
# the outcome, time and bumps from the bag, with your measurements -> one row of logs/real_trials.csv
python3 tools/replay.py logs/real_4 -o logs/replay_4 --calib logs/ir_calib.json
# the belief mean and its RMS radius along the real route (logs/replay_4.png)
