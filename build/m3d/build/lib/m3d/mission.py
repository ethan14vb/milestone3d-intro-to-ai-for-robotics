# ----- [Step 2] The IR model, the feature network and the door network -----
"""Milestone 3D reference mission: from the marked start beside the instructor's cabinet, reach the door of room 206
and stop in the doorway, using the known map of the room on a 0.2 m grid.

Sensors (the real robot's topics): /ir_intensity (7 IR proximity readings, range about 0.2 m), /hazard_detection
(bumps), /imu (heading), /odom (distance driven). Command: /cmd_vel (TwistStamped; -p stamped:=false gives Twist,
for Humble firmware).

The rows of tables reach the north and south walls, so the only route is: the front lane (between the first row and
the cabinet), the east-west aisle, and the back lane along the west wall up to the door. In the aisle the table ends
are at the edge of IR range, so the robot is localized there mostly by odometry; the planner weighs this uncertainty
against the cost of bumping into tables and chairs.

The file is one class per step of the assignment, joined by the node class Mission at the end:
  Evidence      (Step 2) IR ranges, the feature network per IR group, the door network
  Localization  (Step 3) the particle filter (x, y, heading bias) on the known map
  Navigation    (Step 4) POMCP on cells drawn from the particles, the executor with its wall servo, the bump reflex,
                the door check, the stopping rule
  Safety        (Step 6) speed limits, the stale-sensor stop, the zero command on exit
  Mission       (Step 7) the node: subscriptions, the cmd_vel type parameter, the main loop

Run (simulation):   python3 m3d/mission.py --debug-gt --ros-args -p use_sim_time:=true
Run (robot):        ros2 run m3d mission --calib logs/ir_calib.json --ros-args -p use_sim_time:=false -p stamped:=false
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from irobot_create_msgs.msg import HazardDetectionVector, IrIntensityVector


def package_dir():
    """src/m3d when run from the source tree (python3 m3d/mission.py), else the installed share/m3d."""
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if os.path.isdir(os.path.join(here, 'provided')):
        return here
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory('m3d')


PKG = package_dir()
sys.path.insert(0, os.path.join(PKG, 'provided'))
from pomcp import POMCP                                                                         # noqa: E402
from particle_filter import FilterModel, ParticleFilter                                         # noqa: E402
from room206 import GridMap, Room206Nav, SOLVER, P_C_GIVEN_MAP, FLAT, DIRS, doorway             # noqa: E402

# IR model (Equation 2): I = I0 exp(-r / SCALE), r the distance from the bumper; no return below I_MIN. These are the
# simulator's values. On the robot, --calib loads one (I0, SCALE) per sensor, fitted by tools/ir_calib.py (Step 9).
I0, SCALE, I_MIN = 3500.0, 0.0365, 25
CALIB = {}                     # sensor name -> (I0, SCALE); filled from --calib
R_ROBOT = 0.17                 # robot radius; the IR sensors sit on the bumper, at this distance from the center

# Feature network, one per IR group: class C in {flat, leg, none}, children E_hit, E_multi, E_bump.
GROUPS = {'L': ('side_left', 'left'), 'F': ('front_left', 'front_center_left', 'front_center_right'),
          'R': ('front_right', 'right')}
GROUP_DIR = {'L': math.pi / 2, 'F': 0.0, 'R': -math.pi / 2}       # direction of each group, relative to the heading
PRIOR_C = np.array([0.25, 0.10, 0.65])
P_HIT = np.array([[0.05, 0.15, 0.80],          # P(E_hit = none / some / most | C), rows C = flat, leg, none
                  [0.45, 0.45, 0.10],
                  [0.97, 0.025, 0.005]])
P_MULTI = np.array([0.60, 0.10, 0.01])          # P(E_multi = 1 | C)
P_BUMP = np.array([0.10, 0.30, 0.01])           # P(E_bump = 1 | C)
TEMPER = 0.7                   # exponent on each feature likelihood (successive windows are not independent)

# Door network: P(child | D = door), P(child | D = other).
PRIOR_D = 0.2
P_A = (0.95, 0.50)             # wall ran >= 0.3 m before it ended
P_G = ((0.05, 0.90, 0.05),     # opening length short (< 0.5 m) / door-sized (0.5-1.1 m) / long (> 1.1 m)
       (0.45, 0.25, 0.30))
P_F = (0.90, 0.15)             # a wall in front closes the opening
P_K = (0.05, 0.40)             # legs seen on the left inside the opening


def load_cpts(path):
    """Replace the CPTs above by learned ones (tools/learn_cpts.py writes this JSON file)."""
    global PRIOR_C, P_HIT, P_MULTI, P_BUMP, PRIOR_D, P_A, P_G, P_F, P_K
    c = json.load(open(path))
    PRIOR_C, P_HIT = np.array(c['prior_c']), np.array(c['p_hit'])
    P_MULTI, P_BUMP = np.array(c['p_multi']), np.array(c['p_bump'])
    if 'p_a' in c:
        PRIOR_D, P_A, P_G, P_F, P_K = c['prior_d'], tuple(c['p_a']), tuple(map(tuple, c['p_g'])), \
            tuple(c['p_f']), tuple(c['p_k'])


def ir_range(name, i):
    """Distance (m) from the bumper to what the sensor sees, by inverting Equation 2; None when there is no return."""
    i0, s = CALIB.get(name, (I0, SCALE))
    return -s * math.log(i / i0) if i >= I_MIN else None


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def feature_posterior(e_hit, e_multi, e_bump):
    """Feature network: P(C | E_hit, E_multi, E_bump) by Bayes' rule (the children are independent given C)."""
    p = PRIOR_C * P_HIT[:, e_hit] * (P_MULTI if e_multi else 1 - P_MULTI) * (P_BUMP if e_bump else 1 - P_BUMP)
    return p / p.sum()


def window_evidence(samples, bumps):
    """The evidence of each IR group over one window: samples is a list of {sensor: range or None}, bumps the set
    of bumper zones hit. E_hit: 0 no sample with a return, 1 fewer than 60% of the samples, 2 more; E_multi: two
    or more sensors of the group returned at once in at least 30% of the samples."""
    n, ev = len(samples), {}
    for s, names in GROUPS.items():
        hits = [sum(1 for k in names if smp.get(k) is not None) for smp in samples]
        frac = sum(1 for h in hits if h) / n
        ev[s] = (0 if frac == 0 else (1 if frac < 0.6 else 2), int(sum(1 for h in hits if h >= 2) >= 0.3 * n),
                 int(s in bumps))
    return ev


def door_posterior(a, g, f, k):
    """Door network: P(D = door | A, G, F, K); f = None when the opening was left before anything closed it."""
    def lik(n):
        p = (P_A[n] if a else 1 - P_A[n]) * P_G[n][g] * (P_K[n] if k else 1 - P_K[n])
        return p if f is None else p * (P_F[n] if f else 1 - P_F[n])
    pd, po = PRIOR_D * lik(0), (1 - PRIOR_D) * lik(1)
    return pd / (pd + po)


SIDE_SIN = {'side_left': math.sin(math.radians(75)), 'left': math.sin(math.radians(50)),
            'right': math.sin(math.radians(75)), 'front_right': math.sin(math.radians(50))}


class Evidence:
    """Sensor callbacks and the two networks. The window is closed every 0.1 m driven or 0.35 rad turned; its
    feature posteriors go to the filter (Localization.correct_features)."""

    def on_ir(self, m):
        self.t_ir = self.now()
        self.ir = {r.header.frame_id.replace('ir_intensity_', ''): ir_range(
            r.header.frame_id.replace('ir_intensity_', ''), r.value) for r in m.readings
            if r.header.frame_id.startswith('ir_intensity_')}
        self.samples.append(dict(self.ir))

    def on_hazard(self, m):
        for d in m.detections:
            if d.type == d.BUMP:
                f = d.header.frame_id
                self.zone = ('L' if 'left' in f and 'front' not in f else
                             'R' if 'right' in f and 'front' not in f else 'F')
                self.bumps.add(self.zone)
                self.t_bump = self.now()

    def side_range(self, side):
        """Distance from the robot's center to a wall on that side, from the side IR sensors (None: no return).
        The side sensors look 75 and 50 degrees off the heading, so a range r is r sin(angle) across."""
        names = ('side_left', 'left') if side == 'L' else ('right', 'front_right')
        d = [R_ROBOT * SIDE_SIN[k] + self.ir[k] * SIDE_SIN[k] for k in names if self.ir.get(k) is not None]
        return min(d) if d else None

    def front(self):
        r = [self.ir.get(k) for k in ('front_left', 'front_center_left', 'front_center_right')]
        r = [x for x in r if x is not None]
        return min(r) if r else None

    def window(self):
        if self.travel < 0.1 and abs(wrap(self.theta - self.theta_win)) < 0.35:
            return
        if not self.samples:
            return
        ev = window_evidence(self.samples, self.bumps)
        post = {s: feature_posterior(*e) for s, e in ev.items()}
        self.feat = {s: 'fln'[int(np.argmax(q))] for s, q in post.items()}
        if self.a.log_windows:             # for tools/learn_cpts.py: the evidence, heading, belief and true pose
            x, y = self.mean()
            print('WIN ' + json.dumps(dict(t=round(self.now() - (self.t0 or self.now()), 2), ev=ev,
                                           th=round(self.theta, 3), est=(round(x, 3), round(y, 3)),
                                           sd=round(self.spread(), 3), gt=self.gt)), flush=True)
        self.correct_features(post)
        self.correct_ranges()
        self.samples, self.bumps, self.travel, self.theta_win = [], set(), 0.0, self.theta

    def watch_door(self, heading):
        """Track the left wall while heading north; return True once when it ends after a run (an EDGE)."""
        if heading != 1:
            self.door_ev = None
            return False
        if self.door_ev is None:
            self.door_ev, self.side_r = dict(run=0.0, d=self.dist, lost=0.0), []
        ev = self.door_ev
        dd, ev['d'] = self.dist - ev['d'], self.dist
        r = self.side_range('L')
        if r is not None:
            ev['run'] += dd + ev['lost']
            ev['lost'] = 0.0
            self.side_r = (self.side_r + [r])[-20:]
            return False
        ev['lost'] += dd
        if ev['run'] > 0.05 and ev['lost'] >= 0.04:                   # 4 cm without a return: the wall ended
            self.log(f'EDGE left wall ended after {ev["run"]:.2f} m')
            self.edge = dict(run=ev['run'], xw=float(np.median(self.side_r)) if self.side_r else None)
            self.door_ev = None                                          # one event per wall end
            return True
        if ev['lost'] >= 0.04:
            ev['run'], ev['lost'] = 0.0, 0.0
        return False


# ----- [Step 3] The particle filter on the known map -----
N_PART = 1000
Q_ALONG = 0.02                 # m of standard deviation per sqrt(m) driven, along and across the motion
Q_BIAS = 0.008                 # rad per sqrt(m) driven: random walk of each particle's heading bias
BIAS0 = 0.045                  # rad, initial spread of the heading bias (IMU offset at the start)
# BIAS0 and Q_BIAS were set from the trials (0.02 and 0.004 before): the robot is placed by hand with up to 4 degrees
# of yaw error (sd 0.04 rad) while the mission is given exactly west, and across the 5 m aisle, where no sensor is in
# range, the cross-track error grew with a heading bias of sd 0.028 rad (max 0.054). With the narrower values the
# belief stayed pinned to the aisle's centerline while the robot drifted 0.4 m, and 27% of the logged errors exceeded
# twice the belief's RMS radius (about 2% for a calibrated belief); tools/belief_check.py measures this.
SIGMA_R = 0.03                 # m, side wall range: IR against the map (IR noise plus the grid's wall placement)
# [team] augmented MCL (Thrun, Burgard, Fox, Probabilistic Robotics, 2005, Table 8.3): short- and long-term averages of
# the measurement likelihood; when the short one falls below the long one, the evidence no longer fits the belief and a
# share max(0, 1 - w_fast / w_slow) of the particles is redrawn around the mean (--aug-mcl, off by default)
AUG_SLOW, AUG_FAST = 0.01, 0.2  # the averages' rates (alpha_slow << alpha_fast)
AUG_MAX = 0.10                 # at most this share of the particles is redrawn per update
AUG_SD = 0.5                   # m, spread of the redrawn particles around the mean
FLOOR_R = 0.05                 # likelihood floor, for walls that are seen but not on the map (a cabinet moved)


class Room206Filter(FilterModel):
    """The filter's model on the known map (the general filter is provided/particle_filter.py). A particle is
    (x, y, b): the position in the room's frame and a heading bias b, so that its heading is theta + b, theta the
    IMU heading. The control is u = (ds, theta). The observations z are:
        ('features', post, theta)   the feature posteriors of the IR groups (soft evidence)
        ('range', side, r, theta)   a wall seen by a side IR group at r from the robot's center
        ('door', p)                 P(door) from the door network, at a wall end while heading north"""

    def __init__(self, m, extra, door_c):
        self.m, self.extra, self.door_c = m, extra, door_c          # extra: obstacles found (updated in place)

    def transition(self, P, u, rng):
        """ds along each particle's heading, plus noise growing with sqrt(ds); the bias takes a random walk."""
        ds, theta = u
        n, s = len(P['x']), math.sqrt(abs(ds))
        P['b'] += Q_BIAS * s * rng.standard_normal(n)
        th = theta + P['b']
        da = ds + Q_ALONG * s * rng.standard_normal(n)
        dl = Q_ALONG * s * rng.standard_normal(n)
        P['x'] += da * np.cos(th) - dl * np.sin(th)
        P['y'] += da * np.sin(th) + dl * np.cos(th)

    def likelihood(self, P, z):
        if z[0] == 'features':
            # L = prod_s [ sum_C P(C | map class on side s) P(C | E_s) / P(C) ] ^ TEMPER
            _, post, theta = z
            like = np.ones(len(P['x']))
            for s, q in post.items():
                exp = self.m.class_at(P['x'], P['y'], theta + P['b'] + GROUP_DIR[s])
                like *= (P_C_GIVEN_MAP[exp] @ (q / PRIOR_C)) ** TEMPER
            return like
        if z[0] == 'range':
            # L = N(r_IR - r_map(particle); SIGMA_R), against the first mapped flat surface on that side, with a
            # floor of FLOOR_R (also for a particle with no such surface within reach)
            _, side, r, theta = z
            rm = self.map_ranges(P['x'], P['y'], theta + P['b'] + (math.pi / 2 if side == 'L' else -math.pi / 2))
            like = np.where(np.isnan(rm), FLOOR_R, np.exp(-0.5 * ((r - np.nan_to_num(rm)) / SIGMA_R) ** 2))
            return np.maximum(like, FLOOR_R)
        if z[0] == 'door':
            # P(door) for the particles near the door, P(other) for the rest, each over its prior
            p = z[1]
            return np.where(self.near_door(P), p / PRIOR_D, (1 - p) / (1 - PRIOR_D))
        raise ValueError(z[0])

    def valid(self, P):
        """Zero weight inside walls, tables, chair strips and the obstacles found."""
        i, j = self.m.cells(P['x'], P['y'])
        return ~(self.m.occ | self.extra)[i, j]

    def recover(self, P, w, rng):
        """Every particle ruled out: spread the belief around its mean (sd 0.3 m), keeping the biases."""
        x, y = float(w @ P['x']), float(w @ P['y'])
        n = len(w)
        return dict(P, x=x + 0.3 * rng.standard_normal(n), y=y + 0.3 * rng.standard_normal(n))

    def near_door(self, P):
        """Particles from which a left wall ending while heading north is the door's south jamb."""
        x0, y0 = self.door_c
        return (P['x'] < x0 + 0.75) & (P['y'] > y0 - 0.95) & (P['y'] < y0 + 0.1)

    def map_ranges(self, x, y, a, reach=0.5):
        """Vectorized map_range: distance to the first mapped flat surface, NaN when none or not flat."""
        out = np.full(len(x), np.nan)
        live = np.ones(len(x), bool)
        c, s = np.cos(a), np.sin(a)
        for k in range(1, int(reach / 0.02) + 1):
            i, j = self.m.cells(x + 0.02 * k * c, y + 0.02 * k * s)
            hit = live & self.m.occ[i, j]
            out[hit & (self.m.cls[i, j] == FLAT)] = 0.02 * k
            live &= ~hit
        return out


class Localization:
    """The node's side of the filter: it feeds the odometry, the evidence windows and the door network to
    ParticleFilter(Room206Filter) and reads the belief from it."""

    def init_particles(self, a):
        n, r = N_PART, self.rng
        self.flt = Room206Filter(self.m, self.extra, self.door_c)
        self.pf = ParticleFilter(self.flt, {'x': a.start[0] + a.start_sigma * r.standard_normal(n),
                                            'y': a.start[1] + a.start_sigma * r.standard_normal(n),
                                            'b': BIAS0 * r.standard_normal(n)}, rng=r)

    def on_imu(self, m):
        q = m.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.yaw0 is None:
            self.yaw0 = yaw
        self.theta = wrap(yaw - self.yaw0 + self.start[2])

    def on_odom(self, m):
        self.t_odom = self.now()
        p, q = m.pose.pose.position, m.pose.pose.orientation
        oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.odom_prev is not None and self.yaw0 is not None:
            dx, dy = p.x - self.odom_prev[0], p.y - self.odom_prev[1]
            self.predict(dx * math.cos(oyaw) + dy * math.sin(oyaw))   # signed distance along the heading
        self.odom_prev = (p.x, p.y)

    def predict(self, ds):
        """At every /odom message: the motion update with the distance driven and the IMU heading."""
        self.travel += abs(ds)
        self.dist += abs(ds)
        if ds != 0.0:
            self.pf.predict((ds, self.theta))

    def correct(self, z, why):
        s = None
        if self.a.aug_mcl and z[0] in ('features', 'range'):
            # [team] augmented MCL: the likelihood of z averaged over the belief, tracked per kind of evidence
            w_avg = float(self.pf.w @ (self.flt.likelihood(self.pf.P, z) * self.flt.valid(self.pf.P)))
            s = self.aug.setdefault(z[0], [w_avg, w_avg])
            s[0] += AUG_SLOW * (w_avg - s[0])
            s[1] += AUG_FAST * (w_avg - s[1])
        if not self.pf.update(z):
            self.log(f'RESET belief ({why})')
        if s is not None and s[0] > 0:
            share = min(AUG_MAX, max(0.0, 1.0 - s[1] / s[0]))
            n = int(share * N_PART)
            if n > 0:
                x, y = self.mean()
                k = self.rng.choice(N_PART, n, replace=False)
                self.pf.P['x'][k] = x + AUG_SD * self.rng.standard_normal(n)
                self.pf.P['y'][k] = y + AUG_SD * self.rng.standard_normal(n)
                self.pf.w[k] = 1.0 / N_PART
                self.pf.w /= self.pf.w.sum()
                self.n_injected += n

    def correct_features(self, post):
        self.correct(('features', post, self.theta), 'features')

    def correct_ranges(self):
        for side in ('L', 'R'):
            r = self.side_range(side)
            if r is not None:
                self.correct(('range', side, r, self.theta), 'range ' + side)

    def correct_door(self, p):
        self.correct(('door', p), 'door')

    def mean(self):
        return self.pf.mean('x', 'y')

    def spread(self):
        """RMS radius of the belief: the root-mean-square distance of the particles from their mean."""
        return self.pf.spread('x', 'y')

    def cells(self):
        return self.m.cells(self.pf.P['x'], self.pf.P['y'])

    def mode_cell(self):
        return self.pf.mode(self.cells(), self.m.occ.shape)

    def near_door(self):
        return self.flt.near_door(self.pf.P)

    def publish_belief(self):
        """Once a second: the belief as an OccupancyGrid on /m3d/belief (for RViz) and a status line."""
        if self.t0 is None:
            return
        h = self.pf.histogram(self.cells(), self.m.occ.shape)
        g = OccupancyGrid()
        g.header.frame_id = 'map'
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution, g.info.width, g.info.height = self.m.res, self.m.nx, self.m.ny
        g.info.origin.position.x, g.info.origin.position.y = self.m.x0, self.m.y0
        g.info.origin.orientation.w = 1.0
        g.data = np.clip(np.round(100 * h / max(h.max(), 1e-9)), 0, 100).astype(np.int8).flatten().tolist()
        self.pub_b.publish(g)
        if self.a.dump_particles and self.dist >= self.next_dump:      # for tools/belief_check.py: every 2 m
            os.makedirs(self.a.dump_particles, exist_ok=True)
            np.savez(os.path.join(self.a.dump_particles, f'particles_{self.next_dump:04.1f}.npz'), x=self.pf.P['x'],
                     y=self.pf.P['y'], w=self.pf.w, gt=np.array(self.gt or (np.nan, np.nan)), t=self.now() - self.t0)
            self.next_dump += 2.0
        if not self.done:
            x, y = self.mean()
            gt = f' gt=({self.gt[0]:.2f},{self.gt[1]:.2f})' if self.gt else ''
            print(f'[{self.now() - self.t0:7.1f}] {self.act} est=({x:.2f},{y:.2f},{self.theta:.2f}) '
                  f'P(doorway)={self.p_region():.2f} sd={self.spread():.2f} feat={self.feat}{gt}', flush=True)


# ----- [Step 4] Planning with POMCP, the executor, the door check and the stopping rule -----
R_REF = 0.13                   # m, side IR range held by the wall servo (center 0.30 m from the wall: mid-cell)


class Navigation:
    """One decision per macro-action: plan on cells drawn from the particles, drive the move, and take the decisions
    that the tree does not (bump reflex and obstacle marks, door check, stop)."""

    def step(self):
        """The control loop (20 Hz)."""
        if self.done or self.yaw0 is None or self.odom_prev is None:
            return
        t = self.now()
        if self.t0 is None:
            self.t0 = t
            self.log(f'START est={self.mean()} P(doorway)={self.p_region():.2f}')
        if self.stale(t):
            return
        self.window()
        if t - self.t0 > self.a.timeout:
            self.finish('TIMEOUT')
            return
        if self.act is None:
            self.send(0.0, 0.0)
            if self.p_region() >= self.a.p_star:              # Equation 1: p_star = c_F / (c_F + c_M)
                self.finish('STOP')
                return
            self.begin(self.plan())
            return
        if self.act == 'door':
            self.door_check(t)
        else:
            self.execute(t)

    def p_region(self):
        """P(robot in the doorway): the weight of the particles within 0.25 m of the door's center."""
        x0, y0 = self.door_c
        return self.pf.mass(np.hypot(self.pf.P['x'] - x0, self.pf.P['y'] - y0) <= 0.25)

    def plan(self):
        """POMCP from a.particles cells drawn from the filter (with the heading rounded to a compass direction)."""
        self.expire_marks()
        t = time.time()
        k = self.pf.sample(self.a.particles)
        i, j = self.m.cells(self.pf.P['x'][k], self.pf.P['y'][k])
        h = int(round(self.theta / (math.pi / 2))) % 4
        parts = [self.snap(int(a), int(b), h) for a, b in zip(i, j)]
        parts = [p for p in parts if p is not None] or [(int(i[0]), int(j[0]), h)]
        a, stats = self.planner.plan(parts)
        self.n_plans += 1
        rev = None if self.prev_dir is None else (self.prev_dir + 2) % 4
        if self.a.reverse_margin > 0 and a[0] == rev:
            # [team] hysteresis: the planner reverses the last move; when another action that does not reverse it is
            # within reverse_margin of its value (and was tried often enough to trust that value), keep going instead.
            # Near-ties are decided by the tree's sampling noise, and alternating W1/E1 left the robot in place.
            q_a = stats[a][1]
            alt = [(b, q) for b, (nv, q) in stats.items() if b[0] != rev and nv >= 30]
            if alt:
                b, q_b = max(alt, key=lambda bq: bq[1])
                if q_b >= q_a - self.a.reverse_margin:
                    self.log(f'HOLD {"ENWS"[b[0]]}{b[1]} instead of {"ENWS"[a[0]]}{a[1]} ({q_b:.1f} vs {q_a:.1f})')
                    a = b
        self.prev_dir = a[0]
        x, y = self.mean()
        top = sorted(stats.items(), key=lambda kv: -kv[1][1])[:3]
        self.log(f'PLAN {"ENWS"[a[0]]}{a[1]} est=({x:.2f},{y:.2f}) P(doorway)={self.p_region():.2f} '
                 f'sd={self.spread():.2f} ' + ' '.join(f'{"ENWS"[b[0]]}{b[1]}:{q:.0f}/{n}' for b, (n, q) in top)
                 + f' {time.time() - t:.2f}s')
        return a

    def snap(self, i, j, h):
        """A particle in a cell where the planner's robot does not fit (next to an obstacle) is planned from the
        nearest neighboring cell where it does; the real robot fits there when it is within a few cm of the edge."""
        if self.model.ok[i, j]:
            return i, j, h
        for di, dj in ((0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            a, b = i + di, j + dj
            if 0 <= a < self.m.ny and 0 <= b < self.m.nx and self.model.ok[a, b]:
                return a, b, h
        return None

    def begin(self, a):
        """Target: k cells in direction d from the cell of the belief mean, laterally at the center of the most
        likely cell (the mode), which a belief split between two columns does not average away."""
        d, k = a
        i, j = self.m.cell(*self.mean())
        mi, mj = self.mode_cell()
        di, dj = DIRS[d]
        i, j = (i + k * di, mj) if di else (mi, j + k * dj)
        self.act, self.sub = a, dict(phase='turn', tgt=self.m.center(i, j), t=self.now())

    def turn_to(self, ang):
        """Rotate in place toward ang; True once aligned."""
        e = wrap(ang - self.theta)
        if abs(e) < 0.04:
            return True
        self.send(0.0, max(-self.W_MAX, min(self.W_MAX, 2.5 * e)) if abs(e) > 0.15 else max(0.25, 1.5 * abs(e))
                  * math.copysign(1, e))
        return False

    def contact(self, t):
        return t - self.t_bump < 0.3 or (self.front() is not None and self.front() < 0.07)

    def execute(self, t):
        """Drive the macro-action: turn to its direction, then pursue the target cell's center (steering toward a
        point at least 0.25 m ahead on the move's line); on a contact, back off 6 cm and mark the obstacle."""
        d, _ = self.act
        s = self.sub
        ang = d * math.pi / 2
        if s['phase'] == 'turn':
            if not self.turn_to(ang):
                return
            s['phase'] = 'drive'
        if s['phase'] == 'back':
            if self.dist - s['d0'] < 0.06:
                self.send(-0.06, 0.0)
                return
            self.act = None
            return
        edge = self.watch_door(d)
        learn = self.a.learn_door > 0 and d == 1                     # collecting door events for learn_cpts.py
        timer = learn and t - (self.t0 if self.t_door is None else self.t_door) >= self.a.learn_door
        if (edge and (learn or self.pf.mass(self.near_door()) >= self.a.door_trigger)) or timer:
            if not edge:                                             # a timed check: no wall end, the run so far
                self.edge = dict(run=self.door_ev['run'] if self.door_ev else 0.0, xw=None)
                self.door_ev = None
            self.t_door = t
            self.act, self.sub = 'door', dict(phase='north', d0=self.dist, legs=False, learn=learn, **self.edge)
            self.door_check(t)
            return
        if self.contact(t):
            self.send(0.0, 0.0)
            self.mark_obstacle(t - self.t_bump < 0.3)
            s['phase'], s['d0'] = 'back', self.dist
            return
        x, y = self.mean()
        ux, uy = math.cos(ang), math.sin(ang)
        ex, ey = s['tgt'][0] - x, s['tgt'][1] - y
        along, lat = ex * ux + ey * uy, -ex * uy + ey * ux
        if along < 0.02 or t - s['t'] > 10.0:
            self.send(0.0, 0.0)
            self.act = None
            return
        lat = self.wall_servo(x, y, ang, lat)
        want = ang + math.atan2(lat, max(along, 0.25))
        self.send(min(self.V_MAX, 0.6 * along + 0.04), 2.5 * wrap(want - self.theta))

    def wall_servo(self, x, y, ang, lat):
        """Lateral error (m, positive to the left) from the side IR when the map has a wall beside the move: hold
        the side range at R_ROBOT + R_REF instead of following the belief."""
        for side, sgn in (('L', 1.0), ('R', -1.0)):
            rm = self.map_range(x, y, ang + sgn * math.pi / 2)
            if rm is None:                         # no wall within 0.6 m on this side of the map
                continue
            r = self.side_range(side)              # the IR range when the wall is seen, else the map's
            return sgn * max(-0.1, min(0.1, (r if r is not None else rm) - (R_ROBOT + self.a.r_ref)))
        return lat

    def map_range(self, x, y, a, reach=0.6):
        """Distance from (x, y) along direction a to the first mapped wall or other flat surface (None when the
        first obstacle within reach is not flat, or there is none)."""
        for k in range(1, int(reach / 0.02) + 1):
            i, j = self.m.cell(x + 0.02 * k * math.cos(a), y + 0.02 * k * math.sin(a))
            if self.m.occ[i, j]:
                return 0.02 * k if self.m.cls[i, j] == FLAT else None
        return None

    def mark_obstacle(self, bumped):
        """Contact with something the map does not have: mark the cell of the contact point, at the bumper zone that
        was hit (or ahead, for a front IR contact). Found obstacles never cut every route to the door: furniture in
        a lane leaves the lane passable, so a mark that leaves the door unreachable is evidence that an earlier mark
        was misplaced, and the oldest marks are dropped until a route exists."""
        if self.a.mark_sd > 0 and self.spread() > self.a.mark_sd:
            # [team] the belief is too wide to place the contact: a mark would likely land in the wrong cell
            self.log(f'NOMARK the belief is too wide (sd {self.spread():.2f} > {self.a.mark_sd})')
            return
        x, y = self.mean()
        a = self.theta + ({'F': 0.0, 'L': 0.8, 'R': -0.8}[self.zone] if bumped else 0.0)
        i, j = self.m.cell(x + (R_ROBOT + 0.08) * math.cos(a), y + (R_ROBOT + 0.08) * math.sin(a))
        if self.m.occ[i, j] or self.region[i, j] or self.extra[i, j]:
            return
        self.extra[i, j] = True
        self.marks.append((i, j))
        self.mark_t[(i, j)] = self.now()
        self.model.update(self.extra)
        self.log(f'OBSTACLE cell ({i},{j}) at ({self.m.center(i, j)[0]:.2f},{self.m.center(i, j)[1]:.2f})')
        while self.marks and not self.door_reachable():
            k = self.marks.pop(0)
            self.extra[k] = False
            self.model.update(self.extra)
            self.log(f'UNMARK cell {k}: the door was unreachable')

    def expire_marks(self):
        """[team] --mark-ttl: a mark older than TTL seconds is dropped, so that a mark placed while the belief was
        wrong cannot block the route for the rest of the trial; a real obstacle is found again by the next contact."""
        if self.a.mark_ttl <= 0:
            return
        old = [c for c in self.marks if self.now() - self.mark_t.get(c, self.now()) > self.a.mark_ttl]
        for c in old:
            self.marks.remove(c)
            self.extra[c] = False
            self.log(f'EXPIRE cell {c}: older than {self.a.mark_ttl:.0f} s')
        if old:
            self.model.update(self.extra)

    def door_reachable(self):
        c = self.snap(*self.mode_cell(), 0)
        return c is None or self.model.reachable(c[0], c[1])

    def door_check(self, t):
        """The left wall ended while heading north near the door. Drive on until the north wall is in front (or the
        opening is too long for a door), score the door network, and if it is the door, enter it and STOP."""
        s = self.sub
        x0, y0 = self.door_c
        if s['phase'] == 'north':
            gap = self.dist - s['d0']
            if self.side_range('L') is not None and gap > 0.15:
                s['legs'] = True
            f = self.front()
            closed = t - self.t_bump < 0.3 or (f is not None and f < 0.15)
            if not closed and gap < 1.1:
                self.send(0.08, 2.5 * wrap(math.pi / 2 - self.theta))
                return
            self.send(0.0, 0.0)
            g = 0 if gap < 0.5 else (1 if gap <= 1.1 else 2)
            p = door_posterior(s['run'] >= 0.3, g, closed, s['legs'])
            self.p_door_net = p
            self.log(f'DOORNET run={s["run"]:.2f} gap={gap:.2f} front={closed} legs={s["legs"]} P(door)={p:.2f} '
                     f'P(near door)={self.pf.mass(self.near_door()):.2f}{" learn" if s.get("learn") else ""}')
            if s.get('learn'):                 # data collection: no correction, no entry; the mission goes on
                self.act = None
                return
            self.correct_door(p)
            if p < self.a.p_door:
                self.act = None
                return
            # the pose from the two walls: north wall in front, west wall from the side ranges before the edge
            yn = self.a.north_wall - R_ROBOT - (f if f is not None and not t - self.t_bump < 0.3 else 0.0)
            # the side range fixes x only when the wall that ended was the west wall: a long run, a range that
            # agrees with the belief, and the map's west wall beside the robot (a chair also ends, and is not it)
            x_b = self.mean()[0]
            xw = x_b if s['xw'] is None else self.a.west_wall + s['xw']
            if s['run'] < 0.3 or abs(xw - x_b) > 0.25 or self.map_range(x_b, self.mean()[1] - 0.5, math.pi) is None:
                self.log(f'ANCHOR x from the belief ({x_b:.2f}), side range {s["xw"]} not the west wall')
                xw = x_b
            self.pf.replace(x=xw + 0.02 * self.rng.standard_normal(N_PART),
                            y=yn + 0.02 * self.rng.standard_normal(N_PART))
            self.log(f'ANCHOR pose=({xw:.2f},{yn:.2f}) from the west and north walls')
            s['phase'] = 'turn'
        if s['phase'] == 'turn':
            if not self.turn_to(math.pi):
                return
            s['phase'] = 'west'
        x, y = self.mean()
        if x - x0 > 0.01 and not t - self.t_bump < 0.3:
            self.send(min(0.1, 0.6 * (x - x0) + 0.03), 2.5 * wrap(math.pi + math.atan2(y - y0, 0.3) - self.theta))
            return
        self.finish('STOP door')

    def log(self, s):
        """A status line on /m3d/status (trial.py and the bag record it) and on the console."""
        msg = String()
        msg.data = s
        self.status.publish(msg)
        gt = f' gt=({self.gt[0]:.2f},{self.gt[1]:.2f})' if self.gt else ''
        print(f'[{self.now() - (self.t0 or self.now()):7.1f}] {s}{gt}', flush=True)

    def finish(self, why):
        self.stop()
        x, y = self.mean()
        self.log(f'{why} est=({x:.2f},{y:.2f}) P(doorway)={self.p_region():.2f} P(door net)={self.p_door_net} '
                 f'plans={self.n_plans}' + (f' injected={self.n_injected}' if self.a.aug_mcl else ''))
        self.done = True


# ----- [Step 6] Safety: speed limits, the stale-sensor stop and the zero command on exit -----
class Safety:
    """The robot's limits are 0.2 m/s and 1.2 rad/s; the mission stays below them. A Wi-Fi drop silences /ir_intensity
    or /odom: the robot then stops and waits. stop() is called by finish() and by main()'s finally block."""
    V_MAX, W_MAX = 0.15, 1.0
    STALE = 0.5                    # s without /ir_intensity or /odom (laptop receive times)

    def send(self, v, w):
        v = float(max(-self.V_MAX, min(self.V_MAX, v)))
        w = float(max(-self.W_MAX, min(self.W_MAX, w)))
        if self.stamped:
            t = TwistStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.twist.linear.x, t.twist.angular.z = v, w
        else:
            t = Twist()
            t.linear.x, t.angular.z = v, w
        self.cmd.publish(t)

    def stale(self, t):
        """True (and a zero command) when a sensor has been silent for STALE seconds."""
        if t - min(self.t_ir or 0, self.t_odom or 0) > self.STALE:
            if not self.waiting:
                self.log('WAIT sensors silent')
            self.waiting = True
            self.send(0.0, 0.0)
            return True
        self.waiting = False
        return False

    def stop(self):
        for _ in range(3):
            self.send(0.0, 0.0)


# ----- [Step 7] The node: subscriptions, the cmd_vel type parameter and the main loop -----
class Mission(Node, Evidence, Localization, Navigation, Safety):
    def __init__(self, a):
        super().__init__('m3d_mission')
        # Humble firmware takes geometry_msgs/Twist on /cmd_vel, the simulation and newer firmware TwistStamped.
        # A publisher of the wrong type fails silently (the robot does not move), so the type is a parameter.
        self.stamped = self.declare_parameter('stamped', True).value
        self.a = a
        self.m = GridMap(a.map)
        self.start = tuple(a.start)
        self.rng = np.random.default_rng(a.seed)
        self.extra = np.zeros_like(self.m.occ)                       # obstacles found that are not on the map
        self.yaw0, self.theta, self.theta_win = None, a.start[2], a.start[2]
        self.odom_prev = None
        self.travel, self.dist = 0.0, 0.0                            # dist: total |odometry|
        self.samples, self.bumps, self.t_bump, self.zone, self.marks = [], set(), -9.0, 'F', []
        self.ir, self.t_ir, self.t_odom, self.waiting = {}, None, None, False
        self.feat, self.p_door_net = {}, None
        self.act, self.sub = None, {}
        self.door_ev, self.side_r, self.t_door = None, [], None
        self.done, self.t0, self.gt, self.n_plans = False, None, None, 0
        self.next_dump = 0.0
        self.aug, self.n_injected, self.mark_t, self.prev_dir = {}, 0, {}, None    # [team] changes 3, 4 and 5
        self.door_c = tuple(a.door)
        self.init_particles(a)
        self.region = doorway(self.m, self.door_c, radius=0.25)     # the planner's goal cells
        self.model = Room206Nav(self.m, self.region)                    # reference model parameters
        self.planner = POMCP(self.model, SOLVER, rng=self.rng, n_sims=a.sims, depth=a.depth, c=a.c)
        q = qos_profile_sensor_data
        self.create_subscription(IrIntensityVector, '/ir_intensity', self.on_ir, q)
        self.create_subscription(HazardDetectionVector, '/hazard_detection', self.on_hazard, q)
        self.create_subscription(Imu, '/imu', self.on_imu, q)
        self.create_subscription(Odometry, '/odom', self.on_odom, q)
        if a.debug_gt:                                               # simulation only, for the logs; never used
            self.create_subscription(Odometry, '/sim_ground_truth_pose', lambda m: setattr(
                self, 'gt', (round(m.pose.pose.position.x, 3), round(m.pose.pose.position.y, 3))), q)
        self.cmd = self.create_publisher(TwistStamped if self.stamped else Twist, '/cmd_vel', 10)
        self.status = self.create_publisher(String, '/m3d/status', 10)
        self.pub_b = self.create_publisher(OccupancyGrid, '/m3d/belief', 1)
        self.create_timer(0.05, self.step)
        self.create_timer(1.0, self.publish_belief)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9


def arguments(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=os.path.join(PKG, 'worlds', 'map206_labels.csv'))
    ap.add_argument('--start', type=float, nargs=3, default=(7.9, 8.9, math.pi))
    ap.add_argument('--start-sigma', type=float, default=0.1)
    ap.add_argument('--door', type=float, nargs=2, default=(-0.075, 10.65), help='door center (site.yaml)')
    ap.add_argument('--north-wall', type=float, default=11.1, help='y of the north wall inside face')
    ap.add_argument('--west-wall', type=float, default=0.0, help='x of the west wall inside face')
    ap.add_argument('--p-star', type=float, default=0.8, help='c_F / (c_F + c_M)')
    ap.add_argument('--p-door', type=float, default=0.8, help='P(door) at which the door check enters the door')
    ap.add_argument('--door-trigger', type=float, default=0.3,
                    help='P(near door) at which a wall end while heading north starts a door check')
    ap.add_argument('--learn-door', type=float, default=0.0, metavar='SECONDS',
                    help='collect door events for learn_cpts.py: check every wall end heading north, and also every '
                         'SECONDS while heading north; these checks only log DOORNET (no correction, no entry)')
    ap.add_argument('--sims', type=int, default=SOLVER.n_sims, help='POMCP simulations per decision')
    ap.add_argument('--depth', type=int, default=SOLVER.depth)
    ap.add_argument('--c', type=float, default=SOLVER.c)
    ap.add_argument('--particles', type=int, default=1000, help='root particles drawn for POMCP')
    ap.add_argument('--r-ref', type=float, default=R_REF, help='side IR range held by the wall servo (Step 9)')
    ap.add_argument('--calib', help='IR calibration JSON of tools/ir_calib.py (Step 9)')
    ap.add_argument('--cpts', help='learned CPTs, JSON of tools/learn_cpts.py')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--timeout', type=float, default=600.0)
    ap.add_argument('--debug-gt', action='store_true', help='simulation: log /sim_ground_truth_pose')
    ap.add_argument('--log-windows', action='store_true', help='print the evidence of every window (WIN lines)')
    ap.add_argument('--dump-particles', metavar='DIR', help='save the particles every 2 m driven (Step 3)')
    # [team] our changes; every default is the reference's behavior
    ap.add_argument('--q-along', type=float, default=Q_ALONG, help='motion noise, m per sqrt(m) (reference 0.02)')
    ap.add_argument('--q-bias', type=float, default=Q_BIAS, help='heading-bias random walk, rad per sqrt(m) (0.008)')
    ap.add_argument('--aug-mcl', action='store_true', help='augmented MCL: redraw particles when the evidence '
                    'stops fitting the belief')
    ap.add_argument('--reverse-margin', type=float, default=0.0,
                    help='keep going instead of reversing when another action is within this value (0: off)')
    ap.add_argument('--mark-sd', type=float, default=0.0,
                    help='mark an obstacle only when the belief RMS radius is at most this (m; 0: always)')
    ap.add_argument('--mark-ttl', type=float, default=0.0, help='drop obstacle marks older than this (s; 0: never)')
    return ap.parse_known_args(argv)


def main():
    global I_MIN, Q_ALONG, Q_BIAS
    a, ros = arguments()
    Q_ALONG, Q_BIAS = a.q_along, a.q_bias
    if a.calib:
        c = json.load(open(a.calib))
        CALIB.update({k: (v['I0'], v['s']) for k, v in c['sensors'].items()})
        I_MIN = c.get('I_min', I_MIN)
    if a.cpts:
        load_cpts(a.cpts)
    # Without SignalHandlerOptions.NO, rclpy shuts the context down on Ctrl-C before the finally block runs, and
    # the zero command never reaches the robot.
    rclpy.init(args=ros, signal_handler_options=SignalHandlerOptions.NO)
    n = Mission(a)
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.1)
    except KeyboardInterrupt:
        n.log('ABORT (Ctrl-C)')
    finally:
        n.stop()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
