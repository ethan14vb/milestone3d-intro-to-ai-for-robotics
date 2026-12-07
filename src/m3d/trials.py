# ----- [Step 5] trials.py: all 40 trials from the host, at most 2 at a time -----
"""Run the trials of worlds/starts.csv (all 4 worlds x 10 rows, or the worlds given), one container each, P at a
time. From src/m3d on the host:

    python3 trials.py                       # 40 trials -> logs/sim_trials.csv
    python3 trials.py --worlds room206_v2 --out logs/v2.csv
    python3 trials.py --skip-done           # rerun only the rows missing from the CSV

Each container gets its own ROS_DOMAIN_ID, so that parallel simulations do not see each other. The mission is
always given the marked start (7.9, 8.9, west); the simulation spawns the robot at the row's pose."""
import argparse
import csv
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor

ap = argparse.ArgumentParser()
ap.add_argument('--out', default='logs/sim_trials.csv')
ap.add_argument('--worlds', nargs='*')
ap.add_argument('-P', type=int, default=2, help='simulations at a time (each uses 4-5 cores)')
ap.add_argument('--skip-done', action='store_true')
ap.add_argument('--image', default='air-robotics:create3')
ap.add_argument('mission_args', nargs='*', help='after --: passed to the mission, e.g. -- --cpts logs/cpts.json')
a = ap.parse_args()

rows = list(csv.DictReader(open('worlds/starts.csv')))
rows = [r for r in rows if not a.worlds or r['world'] in a.worlds]
if a.skip_done and os.path.exists(a.out):
    done = {(r['world'], r['k']) for r in csv.DictReader(open(a.out))}
    rows = [r for r in rows if (r['world'], r['k']) not in done]
os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
if not os.path.exists(a.out):                  # the header, before two containers append at the same time
    with open(a.out, 'w') as f:
        f.write('world,k,result,success,stop_err,t,dist,bumps,p_door,end_x,end_y,wall_s,events\n')


def run(n_row):
    n, r = n_row
    out = '/m3d/' + a.out
    cmd = ['docker', 'run', '--rm', '-e', f'ROS_DOMAIN_ID={50 + n % 100}', '-v', f'{os.getcwd()}:/m3d', a.image,
           '/m3d/sim/in_sim.sh', r['world'], r['x'], r['y'], r['yaw'],
           'python3', '/m3d/trial.py', r['world'], r['k'], out] + a.mission_args
    with open(os.path.join(os.path.dirname(a.out) or '.', f'{r["world"]}_{r["k"]}.docker.txt'), 'w') as f:
        subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT)           # docker output to a file, not the console
    print('done', r['world'], r['k'], flush=True)


with ThreadPoolExecutor(a.P) as ex:
    list(ex.map(run, enumerate(rows)))
