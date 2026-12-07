# Provided libraries: particle filter and POMCP

Three modules and two examples:

| File | Contents |
|---|---|
| `particle_filter.py` | A general particle filter. It knows nothing about robots or maps and tracks the state of any model given by a vectorized transition and observation likelihood. |
| `pomcp.py` | The general POMCP solver. It knows nothing about robots or maps and plans for any POMDP given as a generative model. |
| `room206.py` | The navigation POMDP of room 206, written against the interface of `pomcp.py`, with the reference parameters, and the map helpers that a filter model of the room needs. |
| `examples/corridor.py` | A robot localized in a corridor with doors: the smallest complete use of `particle_filter.py`. |
| `examples/tiger.py` | The tiger problem: the smallest complete use of `pomcp.py`. |

Both general libraries take the problem as a parameter: you write a model class (the room's motion and sensor
models for the filter, the room's POMDP for the planner) and call the library's functions on it.

```python
import numpy as np
from particle_filter import FilterModel, ParticleFilter

class MyRoomFilter(FilterModel):
    def transition(self, P, u, rng): ...       # move all particles by the odometry u
    def likelihood(self, P, z): ...            # P(z | particle) for an IR reading z, as an array

pf = ParticleFilter(MyRoomFilter(...), {'x': x0, 'y': y0, 'b': b0}, rng=np.random.default_rng(0))
pf.predict(u)                 # every odometry message
pf.update(z)                  # every evidence window
x, y = pf.mean('x', 'y')
```

For the planner, you only set parameters (`Room206Params` and `SolverParams`) and call the solver. You do not need
to change `pomcp.py` or `room206.py`. If you want a different model (other actions, another observation model), subclass
`Room206Nav`, or write your own class that implements `POMDP`, and pass it to the same solver.

```python
import numpy as np
from pomcp import POMCP
from room206 import GridMap, Room206Nav, Room206Params, SOLVER, doorway

m = GridMap('worlds/map206_labels.csv')
model = Room206Nav(m, doorway(m, center=(-0.075, 10.65)),        # goal: free cells within 0.25 m of the door
                   Room206Params(r_bump=-40.0))                    # your parameters (the others keep their values)
planner = POMCP(model, SOLVER.with_(n_sims=2000), rng=np.random.default_rng(0))

a, stats = planner.plan(particles)       # particles: list of (i, j, heading) drawn from your particle filter
# a = (direction, cells): direction 0 E, 1 N, 2 W, 3 S; cells 1 or 2.  stats = {action: (N, Q)}
```

Self-tests (no robot, no ROS):

```
python3 room206.py              # the planner in a closed loop inside its own model: 10 trials from the start
python3 room206.py --noisy      # the world's moves fail three times as often as the planner assumes
python3 room206.py --observed   # baseline: plan from the true state
python3 examples/tiger.py
python3 examples/corridor.py
```

---

## `particle_filter.py`: the general particle filter

A sequential importance resampling filter. The particles are a dict of NumPy arrays of equal length, one array per
state variable (for the room: `x`, `y` and a heading bias `b`), so every function of the model processes all the
particles at once.

### `class FilterModel`: the model interface

| Member | Required | Meaning |
|---|---|---|
| `transition(P, u, rng)` | yes | Samples `x' ~ T(· \| x, u)` for every particle, changing the arrays of `P` in place. `u` is whatever your node passes to `predict` (for the room: the distance driven and the IMU heading). Draw all randomness from `rng`. |
| `likelihood(P, z)` | yes | `P(z \| x)` for every particle, as an array of non-negative numbers (they need not sum to 1). `z` is whatever your node passes to `update`; a tuple whose first item names the kind of evidence (IR classes, a side range, ...) lets one model handle several sensors. |
| `valid(P)` | no | A boolean array, false for particles in impossible states (inside a wall or a table). Their weight is set to 0 at every update. Default: all true. |
| `recover(P, w, rng)` | no | Called when an observation gives weight 0 to every particle. Returns the new particles; their weights become uniform over the valid ones. Default: keep the particles. Spreading them around the weighted mean is a common choice. |

### `class ParticleFilter(model, particles, rng=None, resample_below=0.5)`

| Member | Meaning |
|---|---|
| `predict(u)` | Motion update: `model.transition(P, u, rng)`. |
| `update(z)` | Measurement update: `w *= likelihood(P, z) * valid(P)`, normalized. Resamples (systematic) when the effective sample size falls below `resample_below` times the number of particles. Returns `False` when no particle explained `z` and `recover` was used (log it: it means the model or the map is wrong somewhere). |
| `resample()` | Systematic resampling: evenly spaced picks from one random offset. The weights become uniform. |
| `replace(**arrays)` | Sets state variables directly, with uniform weights (for a pose fixed by a landmark such as the door's jambs). |
| `P`, `w`, `n` | The particles, their weights (sum 1), and their number. |
| `mean(*keys)` | Weighted mean of the named variables (a tuple, or one number for one key). |
| `spread(*keys)` | RMS distance from the mean over the named variables. For `'x', 'y'` this is the belief's radius. |
| `mass(mask)` | The probability of an event given as a boolean array over the particles, such as "within 0.25 m of the door". |
| `histogram(index, shape)`, `mode(index, shape)` | Weight per bin and the heaviest bin, given each particle's bin, such as its grid cell `m.cells(P['x'], P['y'])`. |
| `sample(k)` | Indices of `k` particles drawn in proportion to their weights, for instance the root particles of `POMCP.plan()`. |
| `ess()` | Effective sample size `1 / sum(w^2)`. |

The filter of a room is a `FilterModel` whose `transition` moves each particle along its own heading and whose
`likelihood` compares an IR reading with what the map predicts beside each particle (`GridMap.class_at` and
`P_C_GIVEN_MAP` below). `examples/corridor.py` is the same structure in one dimension.

---

## `pomcp.py`: the general solver

### `class POMDP`: the problem interface

You subclass it and implement `step`. Everything else is optional. States can be any Python values. Actions and
observations must be hashable, because they key the search tree.

| Member | Required | Meaning |
|---|---|---|
| `actions` | yes | A sequence of actions, or a method `actions(self, s)` that returns the actions legal in state `s`. |
| `step(s, a, rng)` | yes | Samples one transition and returns `(s2, o, r, done)`: `s2 ~ T(· \| s, a)`, `o ~ Z(· \| s2, a)`, reward `r`, and `done` true when the episode ends (at the goal, say). Draw all randomness from `rng`, a `numpy.random.Generator`. |
| `leaf_value(s)` | no | Estimated return from `s`, used where the tree stops: at a newly created node and at the depth limit. If you omit it, the solver uses a random rollout of `SolverParams.rollout_depth` steps. A domain heuristic is usually much better (in `room206.py`, the cost-to-go of a fully observed robot). |
| `rollout_action(s, rng)` | no | The action of the default rollout. Default: uniform over the legal actions. |
| `obs_likelihood(s2, a, o, o_sim)` | no | `P(o \| s2, a)`, used only by `ParticleBelief`. `o` is the observation received, `o_sim` the one that `step` produced on the particle's own transition. Default: `o == o_sim`, which is the rejection update of the original POMCP. Override it when observations rarely repeat exactly. |

### `class SolverParams` (frozen dataclass)

Change a value with `SolverParams(n_sims=2000, ...)`, `p.with_(c=3.0)`, or keyword arguments of `POMCP(...)`.

| Field | Default | Meaning |
|---|---|---|
| `n_sims` | 1000 | Simulations per decision. Planning time grows linearly with it. |
| `depth` | 10 | Maximum depth of the tree, in actions. The leaf value is used below it. |
| `c` | 1.0 | UCB1 exploration constant, in the units of the reward. Set it near the spread of the Q values you expect: too small and the search commits early, too large and it is almost uniform. |
| `gamma` | 0.95 | Discount factor. |
| `max_backup_after` | 0 | 0 gives mean backups (the original POMCP). With `k > 0`, once an observation node has `k` visits, its best action's value is backed up instead of the mean of all returns through it (MaxUCT; Keller and Helmert, 2013). |
| `rollout_depth` | 20 | Length of the default random rollout. |

### `class POMCP(model, params=None, rng=None, **overrides)`

| Method | Returns |
|---|---|
| `plan(particles)` | `(action, stats)`. `particles` is a non-empty list of states drawn from the current belief, and `stats` is `{action: (N, Q)}` for every root action. The action returned has the largest `Q`. |
| `advance(a, o)` | Keeps the subtree under action `a` and observation `o` as the root of the next `plan()` (tree reuse). Without it, every `plan()` starts from an empty tree, which is right when the belief comes from an external filter that may disagree with the tree's own model. |
| `root` | The search tree after `plan()`, for inspection. `root.a[action]` is an edge with `N`, `Q` and children `ch[o]`. |

Each simulation:

1. Draw a state from the particles.
2. At every node, choose the action that maximizes `Q(h, a) + c sqrt(ln N(h) / N(h, a))`. Untried actions come first, in the order of `actions`.
3. Sample `step`. Follow the child for `o`, or create it and value it with `leaf_value(s2)`.
4. Back up the return along the path.

### `class ParticleBelief(particles, rng=None, floor=1e-9)`

An unweighted particle belief. `update(model, a, o, step_rng=None)`:

1. Moves every particle with `model.step`.
2. Weights each particle by `model.obs_likelihood(s2, a, o, o_sim) + floor`.
3. Resamples.

The floor keeps a belief that the observation contradicts everywhere from collapsing. It is used in the self-tests.
On the robot, the belief comes from `particle_filter.py` with your model of the room, which weighs particles with
the IR likelihood rather than with exact matches of simulated observations.

### `run_episode(world, planner, s0, belief=None, max_steps=100, rng=None, step_rng=None, observed=False)`

A closed loop without a robot. The true state starts at `s0` and evolves in `world`, a POMDP that may differ from
`planner.model` (noisier, for instance). The planner plans from `belief.particles` and the belief is updated with
`planner.model`. `observed=True` plans from the true state instead. The result is
`Episode(done, steps, ret, trace)`, with `trace` a list of `(a, o, r)`.

---

## `room206.py`: the navigation POMDP of room 206

### The model `Room206Nav(gmap, goal, params=None, obs_cpt=P_C_GIVEN_MAP)`

- **State:** `(i, j, h)`. `(i, j)` is the robot's cell on the 0.2 m grid (`i` rows from the south, `j` columns from the west), and `h` is the heading: 0 E, 1 N, 2 W, 3 S.
- **Actions:** `(d, k)`, which turns to direction `d` and moves `k` = 1 or 2 cells. There are eight actions.
- **Transition:**
  1. The number of cells actually moved is drawn from `step_p[k]`.
  2. The move stops with a bump when the next cell is too close to an obstacle.
  3. With probability `slip` (when there was no bump), the robot ends one cell to the side.
- **Observation:** `(bump, C_left, C_front, C_right)`. Each `C` ∈ {0 flat, 1 leg, 2 none} is drawn from the row of `obs_cpt` for the class that the map predicts on that side of the cell reached.
- **Reward:**
  - `r_turn[0, 90 or 180 degrees]` for the heading change.
  - `r_cell × cost` for every cell entered, where `cost = 1 + coast × w` (coastal navigation).
  - `r_bump` for a bump.
  - `r_goal` on entering a goal cell, which ends the episode.
- **Leaf value:** `r_goal − D(i, j)`, where `D` is the Dijkstra cost-to-go to the goal over the same cell costs.

| Method | Meaning |
|---|---|
| `update(extra)` | `extra` is a boolean array of cells found occupied (bump marks). The model treats them as obstacles and recomputes `ok` (cells where the robot fits), `cost` and `D`. |
| `reachable(i, j)` | Whether the goal can be reached from the cell. |
| `ok`, `cost`, `D` | The arrays above, `ny × nx`. |
| `step`, `leaf_value`, `obs_likelihood` | The `POMDP` interface. |

### `Room206Params` (frozen dataclass): the parameters you tune

| Field | Reference | Meaning |
|---|---|---|
| `step_p` | `{1: ((0, .015), (1, .97), (2, .015)), 2: ((1, .025), (2, .95), (3, .025))}` | `P(cells moved \| cells commanded)` |
| `slip` | 0.01 | Probability of ending one cell to the side. |
| `r_cell` | −1 | Reward per cell entered, multiplied by the cell's coastal cost. |
| `r_turn` | (0, −1, −2) | Reward for turning 0, 90 or 180 degrees. |
| `r_bump` | −25 | Reward for a bump. |
| `r_goal` | 100 | Reward for reaching the doorway. |
| `coast` | 0.5 | Weight of the coastal cost. 0 gives the shortest path, larger values keep the robot near features. |
| `coast_w` | (0, .6, 1, .3, .8) | Information weight of the nearest feature: flat, leg, none, far flat, far leg. |

The motion noise in `step_p` and `slip` describes how well a macro-action lands in the planned cell. The robot's
uncertainty about where it is comes from the particles you pass to `plan()`, so the motion model of your filter
(the `transition` of your `FilterModel`) must match the drift that really occurs.

`NOISY` is a `Room206Params` with three times the motion noise, for robustness tests.

### `SOLVER`: the reference solver parameters

`SolverParams(n_sims=3000, depth=4, c=5.0, gamma=1.0, max_backup_after=16)`. The comments in `room206.py` give the
reason for each value.

### Map helpers

| Name | Meaning |
|---|---|
| `GridMap(path)` | Loads `map206_labels.csv`. Provides `g` (labels), `occ`, `cls` (feature class), `door`, `cell(x, y)`, `cells(x, y)` (vectorized), `center(i, j)`, `door_center()`, `neighbor_class(phi)`, and `class_at(x, y, phi)` (vectorized, for your filter). |
| `doorway(m, center=None, radius=0.25)` | Goal cells: free cells within `radius` of `center`, by default the door of the map. |
| `P_C_GIVEN_MAP` | `P(C \| map class)`, 5 × 3. Use the same table in your filter's likelihood. |
| `FLAT, LEG, NONE, FAR`, `DIRS`, `GROUP_DIR` | Constants. |

### Writing your own model

Subclass `Room206Nav` and override what you change. For example, to make bumps near tables more likely:

```python
class MyNav(Room206Nav):
    def step(self, s, a, rng):
        s2, o, r, done = super().step(s, a, rng)
        ...
        return s2, o, r, done

planner = POMCP(MyNav(m, goal, Room206Params(coast=1.0)), SOLVER, rng=rng)
```

Alternatively, implement `POMDP` from scratch, as `examples/tiger.py` does.

### References

- S. Thrun, W. Burgard and D. Fox, *Probabilistic Robotics*, MIT Press, 2005, Chapters 4 and 8 (particle filters and Monte Carlo localization).
- D. Silver and J. Veness, "Monte-Carlo Planning in Large POMDPs," NeurIPS 2010.
- L. Kocsis and C. Szepesvári, "Bandit Based Monte-Carlo Planning," ECML 2006.
- T. Keller and M. Helmert, "Trial-Based Heuristic Tree Search for Finite Horizon MDPs," ICAPS 2013.
- N. Roy and S. Thrun, "Coastal Navigation with Mobile Robots," NeurIPS 1999.
