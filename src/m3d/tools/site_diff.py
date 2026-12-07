# ----- [Step 0] site_diff.py: the tape-measured site against site.yaml -----
"""Compare worlds/site_measured.yaml (your tape measurements, same keys as site.yaml) with worlds/site.yaml and
print every number that differs, flagging differences of 0.2 m (one map cell) or more.

    python3 tools/site_diff.py [worlds/site.yaml] [worlds/site_measured.yaml]

site_measured.yaml needs only the keys you measured, for example:
    room: {W: 8.93, L: 11.05}
    door: {y0: 10.18, y1: 11.10, width: 0.92}
    rows: {x: [2.12, 4.19, 6.33]}
    aisle: {y: 4.87, width: 1.02}
    cabinet: {center: [8.02, 10.1], size: [0.6, 1.8]}"""
import sys

import yaml


def flat(d, pre=''):
    """{'door': {'y0': 10.2}} -> {'door.y0': 10.2}; lists become door.center[0], door.center[1]."""
    out = {}
    if isinstance(d, dict):
        for k, v in d.items():
            out.update(flat(v, f'{pre}.{k}' if pre else str(k)))
    elif isinstance(d, (list, tuple)):
        for i, v in enumerate(d):
            out.update(flat(v, f'{pre}[{i}]'))
    elif isinstance(d, (int, float)) and not isinstance(d, bool):
        out[pre] = float(d)
    return out


def main():
    ref = flat(yaml.safe_load(open(sys.argv[1] if len(sys.argv) > 1 else 'worlds/site.yaml')))
    mea = flat(yaml.safe_load(open(sys.argv[2] if len(sys.argv) > 2 else 'worlds/site_measured.yaml')))
    print(f'{"key":24s} {"site.yaml":>10s} {"measured":>10s} {"diff":>8s}')
    big = 0
    for k, v in mea.items():
        if k not in ref:
            print(f'{k:24s} {"-":>10s} {v:10.3f}   (not in site.yaml)')
            continue
        d = v - ref[k]
        flag = '  >= one cell' if abs(d) >= 0.2 else ''
        big += bool(flag)
        print(f'{k:24s} {ref[k]:10.3f} {v:10.3f} {d:+8.3f}{flag}')
    print(f'{big} difference(s) of one map cell or more')


if __name__ == '__main__':
    main()
