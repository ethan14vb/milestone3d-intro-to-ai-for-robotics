"""room206: the navigation POMDP of room 206, for the general solver in pomcp.py.

Contents
  GridMap         the known map (map206_labels.csv): labels, obstacles, and the class of feature (flat, leg, none)
                  that the map predicts on each side of every cell
  doorway()       the goal cells: free cells within a radius of the door's center
  Room206Params   the parameters of the model (motion noise, rewards, coastal cost), with the reference values
  Room206Nav      the POMDP: state (i, j, heading), eight macro-actions (1 or 2 cells N, E, S, W), noisy moves,
                  bumps, IR observations, rewards, and a leaf value (the cost-to-go of a fully observed robot)
  SOLVER          the solver parameters with which the reference solution reaches the door, and why

Use
    from pomcp import POMCP
    from room206 import GridMap, Room206Nav, Room206Params, SOLVER, doorway
    m = GridMap('worlds/map206_labels.csv')
    model = Room206Nav(m, doorway(m))                    # or Room206Nav(m, goal, Room206Params(r_bump=-40.0))
    planner = POMCP(model, SOLVER, rng=np.random.default_rng(0))
    a, stats = planner.plan(particles)       # particles: list of (i, j, heading), heading 0 E, 1 N, 2 W, 3 S
    # a = (direction, cells); drive it, update your belief with what the sensors report, plan again.

When the robot finds an obstacle that the map does not have (a chair moved into a lane), mark its cell and call
model.update(extra) with the boolean array of such cells: the model then treats it as occupied and recomputes the
cost-to-go. Run this file (python3 room206.py) for a closed-loop test of the planner inside its own model.
"""
import csv
import heapq
import math
import re
from dataclasses import dataclass, field, replace

import numpy as np

from pomcp import POMDP, SolverParams

# ------------------------------------------------------------------------------------------- map labels and classes
FREE, WALL, CABINET, TABLE, DOOR, ALCOVE, CHAIRS, VOID = 0, 1, 2, 3, 4, 5, 6, 9
OCC = (WALL, CABINET, TABLE, CHAIRS, VOID)
FLAT, LEG, NONE = 0, 1, 2           # feature classes seen by an IR group (the class node C of the feature network)
FAR = 3                             # map class + FAR: the feature is two cells away, at the edge of IR range
MAP_CLASS = {WALL: FLAT, CABINET: FLAT, VOID: FLAT, TABLE: LEG, CHAIRS: LEG, FREE: NONE, DOOR: NONE, ALCOVE: NONE}
GROUP_DIR = (math.pi / 2, 0.0, -math.pi / 2)          # IR groups left, front, right, relative to the heading
DIRS = ((0, 1), (1, 0), (0, -1), (-1, 0))             # heading index 0 E, 1 N, 2 W, 3 S as (di, dj) on the grid
INF = 1e9

# P(C | class the map predicts on that side). Rows: map flat, map leg, map none, map flat two cells away, map leg two
# cells away. Columns: C = flat, leg, none. This is the CPT linking the map to the feature network's class node; the
# planner samples its observations from it and the filter uses it as the likelihood of the feature posteriors.
P_C_GIVEN_MAP = np.array([[0.95, 0.03, 0.02],
                          [0.03, 0.40, 0.57],
                          [0.03, 0.07, 0.90],
                          [0.60, 0.05, 0.35],
                          [0.02, 0.25, 0.73]])

# ------------------------------------------------------------------------------------------------------ parameters
# Search. One decision is taken per macro-action (0.2 or 0.4 m, 2-4 s of driving), so 0.1-0.3 s of planning in
# Python is affordable; 3000 simulations fill the eight root actions with several hundred samples each. Depth 4
# macro-actions (up to 1.6 m) is far enough to see a bump or a turn coming, and shallow enough for the observation
# branches (2 x 3 x 3 x 3 = 54 per action) to get repeated visits; beyond it the leaf value, the exact cost-to-go
# of a fully observed robot, does the rest. c = 5 is in the units of the reward: Q values of neighboring root
# actions differ by 1-2 (one cell, one turn), and c = 40 (the range of returns) makes the search almost uniform.
# No discounting: the horizon is short and the goal ends the episode. Max backups after 2 |A| = 16 visits: with
# pure mean backups the bad actions tried while exploring pull every value toward the same number, the Q gaps at
# the root shrink below the noise, and the robot dithers between neighboring cells.
SOLVER = SolverParams(n_sims=3000, depth=4, c=5.0, gamma=1.0, max_backup_after=16)


@dataclass(frozen=True)
class Room206Params:
    """Parameters of the navigation model; change any of them with Room206Params(name=value, ...)."""
    # Motion noise: P(cells actually moved | cells commanded). Low: a macro-action is driven in closed loop on the
    # belief, so it lands in the planned cell almost always; larger values make the planner fear every move next
    # to a table. (The belief's own spread, which the particles carry, is not part of this.)
    step_p: dict = field(default_factory=lambda: {1: ((0, 0.015), (1, 0.97), (2, 0.015)),
                                                  2: ((1, 0.025), (2, 0.95), (3, 0.025))})
    slip: float = 0.01                      # probability of ending one cell to the side
    r_cell: float = -1.0                    # per cell entered, times the cell's coastal cost
    r_turn: tuple = (0.0, -1.0, -2.0)       # heading change of 0, 90 or 180 degrees (about 2 s per 90 degrees)
    r_bump: float = -25.0                   # a bump: lost time, a backup, and a belief that has to recover
    r_goal: float = 100.0                   # reaching the doorway (terminal)
    # Coastal navigation (Roy and Thrun, 1999): a cell costs 1 + coast * w, where w is the weight of the most
    # informative mapped feature within IR range of the cell (0 next to a wall, 1 where nothing is in range). It
    # makes routes along walls and table ends cheaper than routes through open floor, where the belief only spreads.
    coast: float = 0.5
    coast_w: tuple = (0.0, 0.6, 1.0, 0.3, 0.8)    # flat, leg, none, far flat, far leg

    def with_(self, **kw):
        return replace(self, **kw)


# Moves fail three times as often as the planner assumes: a world for robustness tests.
NOISY = Room206Params(step_p={1: ((0, 0.05), (1, 0.90), (2, 0.05)), 2: ((1, 0.08), (2, 0.84), (3, 0.08))}, slip=0.05)


# -------------------------------------------------------------------------------------------------------- the map
def shift(b, di, dj, fill=0):
    """b moved by (di, dj) cells; the cells uncovered at the edge take the value fill."""
    out = np.full_like(b, fill)
    ny, nx = b.shape
    out[max(0, di):ny + min(0, di), max(0, dj):nx + min(0, dj)] = b[max(0, -di):ny + min(0, -di),
                                                                    max(0, -dj):nx + min(0, -dj)]
    return out


def dilate(m):
    """Boolean array m grown by one cell in the 8 directions."""
    out = m.copy()
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            out |= shift(m, di, dj, False)
    return out


class GridMap:
    """The labeled map: g[i, j] with i = 0 at the south edge and j = 0 at the west edge."""

    def __init__(self, path):
        rows = [r for r in csv.reader(open(path)) if r and not r[0].startswith('#')]
        self.g = np.array(rows, dtype=int)
        head = open(path).readline()
        m = re.search(r'x = ([-0-9.]+) \+ ([0-9.]+) \(j', head)
        n = re.search(r'y = ([-0-9.]+) \+', head)
        self.x0, self.res, self.y0 = float(m.group(1)), float(m.group(2)), float(n.group(1))
        self.ny, self.nx = self.g.shape
        self.occ = np.isin(self.g, OCC)
        self.cls = np.vectorize(MAP_CLASS.get)(self.g)
        self.door = self.g == DOOR
        self._nc = {}

    def cell(self, x, y):
        return int(math.floor((y - self.y0) / self.res)), int(math.floor((x - self.x0) / self.res))

    def cells(self, x, y):
        """Vectorized cell(): arrays of row and column indices, clipped to the map."""
        i = np.clip(np.floor((y - self.y0) / self.res).astype(int), 0, self.ny - 1)
        j = np.clip(np.floor((x - self.x0) / self.res).astype(int), 0, self.nx - 1)
        return i, j

    def center(self, i, j):
        return self.x0 + self.res * (j + 0.5), self.y0 + self.res * (i + 0.5)

    def door_center(self):
        """Center of the door's opening, from the door cells of the map: (-0.10, 10.60) on the 0.1 m grid of
        map206_labels.csv. The missions use the measured center of site.yaml, (-0.075, 10.65) (--door)."""
        di = np.argwhere(self.door)
        rows, col = sorted(set(di[:, 0])), int(di[0, 1])
        return self.center(0, col)[0], self.y0 + self.res * (rows[0] + rows[-1] + 1) / 2

    def neighbor_class(self, phi):
        """Class the map predicts on the side in direction phi, for every cell (array ny x nx). The robot's radius
        (0.17 m) plus the IR range (about 0.2 m) reaches 0.37 m from its center: the cells containing the points
        0.2 m and 0.35 m from the cell's center in direction phi are looked at. A feature in the nearer cell is seen
        from anywhere in the cell, one in the farther cell from part of it only (class + FAR)."""
        offs = tuple((int(round(d * math.sin(phi) / self.res)), int(round(d * math.cos(phi) / self.res)))
                     for d in (0.2, 0.35))
        if offs not in self._nc:
            near = shift(self.cls, -offs[0][0], -offs[0][1], FLAT)
            far = shift(self.cls, -offs[1][0], -offs[1][1], FLAT)
            self._nc[offs] = np.where(near != NONE, near, np.where(far != NONE, far + FAR, NONE))
        return self._nc[offs]

    def class_at(self, x, y, phi):
        """Vectorized: the class the map predicts at continuous positions (x, y) on the side in direction phi
        (arrays), from the points 0.25 m and 0.35 m away (robot radius 0.17 m + IR range about 0.2 m)."""
        c, s = np.cos(phi), np.sin(phi)
        near = self.cls[self.cells(x + 0.25 * c, y + 0.25 * s)]
        far = self.cls[self.cells(x + 0.35 * c, y + 0.35 * s)]
        return np.where(near != NONE, near, np.where(far != NONE, far + FAR, NONE))


def doorway(m, center=None, radius=0.25):
    """Goal cells: free cells whose centers lie within radius (m) of center (default: the door of the map)."""
    cx, cy = center if center is not None else m.door_center()
    x, y = m.center(*np.indices(m.occ.shape))
    return ~m.occ & (np.hypot(x - cx, y - cy) <= radius)


# -------------------------------------------------------------------------------------------------------- the POMDP
class Room206Nav(POMDP):
    """The navigation POMDP on the grid.

    State s = (i, j, h): the robot's cell and its heading index. Action a = (d, k): turn to direction d and move k
    cells. Observation o = (bump, C_left, C_front, C_right) after the move, each C drawn from P(C | map class) of the
    cell reached. Reward: r_turn for the heading change, r_cell times the coastal cost of every cell entered, r_bump
    when the next cell is too close to an obstacle (the move stops there), r_goal on entering a goal cell (terminal).
    """
    actions = [(d, k) for d in range(4) for k in (1, 2)]

    def __init__(self, gmap, goal, params=None, obs_cpt=P_C_GIVEN_MAP):
        self.m, self.goal = gmap, goal
        self.p = params if params is not None else Room206Params()
        self.exp = [[gmap.neighbor_class(h * math.pi / 2 + GROUP_DIR[g]) for g in range(3)] for h in range(4)]
        self.cum = np.cumsum(obs_cpt, axis=1)
        self.update(np.zeros_like(gmap.occ))

    def update(self, extra):
        """Recompute where the robot fits, the coastal cost of every cell, and D, the cost-to-go to the goal
        (Dijkstra, 4-connected). The robot fits in cells at least one cell from every mapped obstacle (robot radius
        0.17 m) and outside every found obstacle. A found obstacle is the cell of a contact point, not a footprint,
        so it is not dilated: a chair in a lane leaves a gap of half a meter, and dilating each contact would close
        it."""
        p, m = self.p, self.m
        self.ok = ~(dilate(m.occ) | extra) | self.goal
        w = np.ones(self.ok.shape)
        for h in range(4):
            w = np.minimum(w, np.array(p.coast_w)[m.neighbor_class(h * math.pi / 2)])
        self.cost = 1.0 + p.coast * w
        ny, nx = self.ok.shape
        D = np.full((ny, nx), INF)
        q = []
        for i, j in np.argwhere(self.goal & self.ok):
            D[i, j] = 0.0
            heapq.heappush(q, (0.0, i, j))
        while q:
            d, i, j = heapq.heappop(q)
            if d > D[i, j]:
                continue
            for di, dj in DIRS:
                a, b = i - di, j - dj                    # a step from (a, b) into (i, j) costs cost[i, j]
                if 0 <= a < ny and 0 <= b < nx and self.ok[a, b] and D[a, b] > d + self.cost[i, j]:
                    D[a, b] = d + self.cost[i, j]
                    heapq.heappush(q, (D[a, b], a, b))
        for i, j in np.argwhere(~self.ok & ~(m.occ | extra)):    # next to an obstacle: through a free neighbor
            D[i, j] = 1 + min((D[i + di, j + dj] for di, dj in DIRS if 0 <= i + di < ny and 0 <= j + dj < nx),
                              default=INF)
        self.D = D

    def reachable(self, i, j):
        return self.D[i, j] < INF / 2

    # ------------------------------------------------------------------------------------- the POMDP interface
    def leaf_value(self, s):
        """Value of a leaf: the return of a fully observed robot from there (r_goal minus the cost-to-go)."""
        d = self.D[s[0], s[1]]
        return self.p.r_goal - d if d < INF else -self.p.r_goal

    def step(self, s, a, rng):
        """(s', o, r, done) for state s and action a."""
        p = self.p
        i, j, h = s
        d, k = a
        u = rng.random()
        for n, pn in p.step_p[k]:
            u -= pn
            if u <= 0:
                break
        di, dj = DIRS[d]
        r, bump = p.r_turn[min((d - h) % 4, (h - d) % 4)], 0
        for _ in range(n):
            a2, b2 = i + di, j + dj
            if not self.ok[a2, b2]:
                bump = 1
                r += p.r_bump
                break
            i, j = a2, b2
            r += p.r_cell * self.cost[i, j]
            if self.goal[i, j]:
                return (i, j, d), (bump, -1, -1, -1), r + p.r_goal, True
        if not bump and rng.random() < p.slip:
            si, sj = DIRS[(d + (1 if rng.random() < 0.5 else 3)) % 4]
            if self.ok[i + si, j + sj]:
                i, j = i + si, j + sj
        return (i, j, d), self.observe((i, j, d), bump, rng), r, False

    def obs_likelihood(self, s2, a, o, o_sim):
        """P(o | s2): the bump must match the particle's own transition; the three classes C are scored with
        P(C | map class) of the cell reached."""
        if o_sim[0] != o[0]:
            return 0.0
        i, j, h = s2
        like = 1.0
        for g in range(3):
            row = self.exp[h][g][i, j]
            like *= self.cum[row][o[g + 1]] - (self.cum[row][o[g + 1] - 1] if o[g + 1] > 0 else 0.0)
        return like

    # --------------------------------------------------------------------------------------------- helpers
    def observe(self, s, bump, rng):
        i, j, h = s
        return (bump,) + tuple(int(np.searchsorted(self.cum[self.exp[h][g][i, j]], rng.random())) for g in range(3))


# ------------------------------------------------------------------------------------------- closed-loop self-test
def closed_loop(m, start, seed, n_part=500, max_steps=150, world=None, observed=False, **solver):
    """Run the planner inside its own model: a true state, a particle belief updated by the model's observation
    likelihood, and the planner's actions. world: Room206Params of the simulated world where it differs from the
    planner's model (NOISY: moves fail three times as often as the planner assumes). observed: plan from the true
    state (the fully observed baseline). solver: SolverParams fields to override. Returns (reached, steps, bumps)."""
    from pomcp import POMCP, ParticleBelief, run_episode
    rng = np.random.default_rng(seed)
    goal = doorway(m)
    planner = POMCP(Room206Nav(m, goal), SOLVER, rng=np.random.default_rng(seed + 1000), **solver)
    ep = run_episode(Room206Nav(m, goal, world), planner, start, ParticleBelief([start] * n_part, rng),
                     max_steps=max_steps, rng=rng, observed=observed)
    return ep.done, ep.steps, sum(o[0] for _, o, _ in ep.trace)


if __name__ == '__main__':
    import argparse
    import os
    import time
    ap = argparse.ArgumentParser(description='Closed-loop test of POMCP inside its own model (no robot).')
    ap.add_argument('--map', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds',
                                                  'map206_labels.csv'))
    ap.add_argument('--trials', type=int, default=10)
    ap.add_argument('--n-sims', type=int, default=SOLVER.n_sims)
    ap.add_argument('--depth', type=int, default=SOLVER.depth)
    ap.add_argument('--c', type=float, default=SOLVER.c)
    ap.add_argument('--max-backup-after', type=int, default=SOLVER.max_backup_after)
    ap.add_argument('--noisy', action='store_true', help='moves fail three times as often as the planner assumes')
    ap.add_argument('--observed', action='store_true', help='plan from the true state (baseline)')
    a = ap.parse_args()
    m = GridMap(a.map)
    i, j = m.cell(7.9, 8.9)
    t0 = time.time()
    res = [closed_loop(m, (i, j, 2), k, world=NOISY if a.noisy else None, observed=a.observed, n_sims=a.n_sims,
                       depth=a.depth, c=a.c, max_backup_after=a.max_backup_after) for k in range(a.trials)]
    ok = [r for r in res if r[0]]
    print(f'n_sims={a.n_sims} depth={a.depth} c={a.c} max_backup_after={a.max_backup_after}: reached {len(ok)}/'
          f'{len(res)}, steps {np.mean([r[1] for r in ok]) if ok else float("nan"):.1f}, '
          f'bumps {np.mean([r[2] for r in res]):.2f}, {time.time() - t0:.0f} s')
