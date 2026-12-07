# ----- [Step 9] ir_calib.py: record, fit and apply the IR calibration -----
"""IR calibration of the real robot (Equation 2 per sensor: I = I0 exp(-r / s), r the distance from the bumper).

    record:  python3 tools/ir_calib.py record --sensor front_center_left --dist 0.05 [--target wall]
             50 /ir_intensity readings of that sensor, appended to logs/ir_raw.csv; run it at every tape mark
             1, 2, ..., 20 cm for every sensor facing the wall, and at 5 cm for a table leg and a chair leg
    fit:     python3 tools/ir_calib.py fit [logs/ir_raw.csv] -o logs/ir_calib.json
             per sensor: I0 and s fitted with scipy.optimize.curve_fit on the readings above the no-return
             level, the residuals in cm, the no-return level (99th percentile of the readings with nothing in
             range), and I_min (the level above which a reading is taken as a return)
    rref:    python3 tools/ir_calib.py rref --calib logs/ir_calib.json
             with the robot at the center of the cell next to a wall (0.30 m from it, wall on the left): the
             range for the wall servo (--r-ref of the mission), from 50 readings of the left group
    selftest: python3 tools/ir_calib.py selftest      (no robot: the fit on synthetic readings of the simulator)

The mission uses the result with: ros2 run m3d mission --calib logs/ir_calib.json --r-ref <value>"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

NAMES = ['side_left', 'left', 'front_left', 'front_center_left', 'front_center_right', 'front_right', 'right']
R_ROBOT = 0.17
SIDE_SIN = {'side_left': math.sin(math.radians(75)), 'left': math.sin(math.radians(50))}


def collect(n_readings, names, args):
    """n_readings messages of /ir_intensity, as {name: [values]}."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from irobot_create_msgs.msg import IrIntensityVector
    rclpy.init(args=args)
    node, got = Node('m3d_ir_calib'), {k: [] for k in names}

    def on_ir(m):
        for r in m.readings:
            k = r.header.frame_id.replace('ir_intensity_', '')
            if k in got:
                got[k].append(r.value)
    node.create_subscription(IrIntensityVector, '/ir_intensity', on_ir, qos_profile_sensor_data)
    while min(len(v) for v in got.values()) < n_readings:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.try_shutdown()
    return {k: v[:n_readings] for k, v in got.items()}


def fit(rows):
    """rows: dicts with sensor, target, dist, value. Returns the calibration and a residual table."""
    from scipy.optimize import curve_fit
    out, report = {}, []
    for k in sorted({r['sensor'] for r in rows}, key=NAMES.index):
        wall = [r for r in rows if r['sensor'] == k and r['target'] == 'wall']
        d = np.array([float(r['dist']) for r in wall])
        v = np.array([float(r['value']) for r in wall])
        far = v[d >= d.max() - 1e-9]                    # the farthest mark: nothing in range
        floor = float(np.percentile(far, 99)) if len(far) else 15.0
        i_min = max(floor * 1.5, floor + 10)           # a return is clearly above the no-return level
        use = v > i_min
        (i0, s), _ = curve_fit(lambda r, i0, s: i0 * np.exp(-r / s), d[use], v[use], p0=(3000.0, 0.04))
        r_hat = -s * np.log(np.maximum(v[use], 1e-9) / i0)
        res = r_hat - d[use]
        out[k] = dict(I0=float(i0), s=float(s), no_return=floor, rms_cm=float(100 * np.sqrt(np.mean(res ** 2))))
        report.append((k, i0, s, floor, 100 * np.sqrt(np.mean(res ** 2)), 100 * np.max(np.abs(res)),
                       float(d[use].max()) if use.any() else 0.0))
        for tgt in ('table_leg', 'chair_leg'):
            leg = [float(r['value']) for r in rows if r['sensor'] == k and r['target'] == tgt]
            if leg:
                out[k][tgt + '_range_at_5cm'] = float(-s * math.log(max(np.median(leg), 1e-9) / i0))
    i_min = max(max(v['no_return'] for v in out.values()) * 1.5, 25)
    return dict(sensors=out, I_min=i_min), report


def selftest():
    """Synthetic readings with the simulator's model and 3% noise: the fit must give I0 = 3500, s = 0.0365."""
    rng = np.random.default_rng(0)
    rows = []
    for k in NAMES:
        for cm in range(1, 21):
            r = cm / 100
            for _ in range(50):
                i = 3500 * math.exp(-r / 0.0365) * (1 + 0.03 * rng.standard_normal())
                rows.append(dict(sensor=k, target='wall', dist=r, value=max(i, 15 + 3 * rng.random())))
    cal, rep = fit(rows)
    show(rep, cal)
    c = cal['sensors']['front_center_left']
    assert abs(c['I0'] - 3500) < 100 and abs(c['s'] - 0.0365) < 0.001, c
    print('selftest PASS')


def show(rep, cal):
    print(f'{"sensor":20s} {"I0":>8s} {"s (m)":>8s} {"no-ret":>7s} {"rms cm":>7s} {"max cm":>7s} {"reach m":>8s}')
    for k, i0, s, fl, rms, mx, reach in rep:
        print(f'{k:20s} {i0:8.0f} {s:8.4f} {fl:7.1f} {rms:7.2f} {mx:7.2f} {reach:8.2f}')
    print(f'I_min = {cal["I_min"]:.0f}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=('record', 'fit', 'rref', 'selftest'))
    ap.add_argument('raw', nargs='?', default='logs/ir_raw.csv')
    ap.add_argument('--sensor', choices=NAMES)
    ap.add_argument('--dist', type=float, help='m from the bumper (tape mark)')
    ap.add_argument('--target', default='wall', choices=('wall', 'table_leg', 'chair_leg'))
    ap.add_argument('--calib', default='logs/ir_calib.json')
    ap.add_argument('-o', '--out', default='logs/ir_calib.json')
    ap.add_argument('-n', type=int, default=50)
    a, ros = ap.parse_known_args()
    if a.mode == 'selftest':
        return selftest()
    if a.mode == 'record':
        v = collect(a.n, [a.sensor], ros)[a.sensor]
        new = not os.path.exists(a.raw)
        os.makedirs(os.path.dirname(a.raw) or '.', exist_ok=True)
        with open(a.raw, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['sensor', 'target', 'dist', 'value'])
            w.writerows([a.sensor, a.target, a.dist, x] for x in v)
        print(f'{a.sensor} {a.target} {a.dist:.2f} m: median {np.median(v):.0f}, sd {np.std(v):.1f} ({len(v)})')
    elif a.mode == 'fit':
        cal, rep = fit(list(csv.DictReader(open(a.raw))))
        show(rep, cal)
        json.dump(cal, open(a.out, 'w'), indent=1)
        print('->', a.out)
    else:
        cal = json.load(open(a.calib))['sensors']
        v = collect(a.n, list(SIDE_SIN), ros)
        d = []
        for k in SIDE_SIN:                          # the mission's side_range(): center-to-wall across the robot
            for x in v[k]:
                r = -cal[k]['s'] * math.log(max(x, 1e-9) / cal[k]['I0'])
                d.append((R_ROBOT + r) * SIDE_SIN[k])
        print(f'side range at the cell center: median {np.median(d):.3f} m -> --r-ref {np.median(d) - R_ROBOT:.3f}')


if __name__ == '__main__':
    sys.exit(main())
