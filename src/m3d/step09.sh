# no robot: the fit on synthetic readings; ends with "selftest PASS"
python3 tools/ir_calib.py selftest
python3 tools/ir_calib.py fit logs/ir_raw.csv -o logs/ir_calib.json
# per sensor: I0, s, the residuals in cm, the no-return level; compare s with 0.0365 m of Equation 2
python3 tools/replay.py logs/teleop_1 -o logs/replay_teleop_1 --calib \
logs/ir_calib.json
# the belief along the drive over the map (logs/replay_teleop_1.png), and its windows as WIN lines
python3 tools/label_windows.py logs/replay_teleop_*.log -o logs/real_labeled.csv \
--suggest
# then fill the column 'label' from the video and the tape marks
python3 tools/learn_cpts.py logs/real_labeled.csv -o logs/cpts_real.json --compare \
logs/cpts_sim.json
