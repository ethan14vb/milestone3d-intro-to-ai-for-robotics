"""pomcp: partially observable Monte Carlo planning (Silver and Veness, 2010) for any POMDP given as a generative model.

The library knows nothing about robots or maps. A problem is described by a class that implements the POMDP
interface below; the solver only ever calls those methods. room206.py is such a problem (the
navigation model of room 206). See README.md for the full API and a worked example.

    from pomcp import POMDP, POMCP, SolverParams, ParticleBelief, run_episode

    class MyProblem(POMDP):
        actions = [...]                                   # or def actions(self, s): ... for state-dependent actions
        def step(self, s, a, rng): ...                    # -> (s2, o, r, done)    REQUIRED
        def leaf_value(self, s): ...                      # optional: value estimate of s (default: random rollout)
        def obs_likelihood(self, s2, a, o, o_sim): ...    # optional, for ParticleBelief (default: o == o_sim)

    planner = POMCP(MyProblem(), SolverParams(n_sims=2000, depth=6), rng=np.random.default_rng(0))
    a, stats = planner.plan(particles)                    # particles: a list of states drawn from your belief

Contents
  POMDP           the interface a problem implements (generative model, optional leaf value and likelihood)
  SolverParams    the solver's parameters, with defaults
  POMCP           the planner: plan(particles) -> (action, {action: (N, Q)}); advance(a, o) to reuse the tree
  ParticleBelief  an unweighted particle belief with the bootstrap (or the original rejection) update
  run_episode     closed-loop test: a true state in a world model, a belief, and the planner
"""
import math
from dataclasses import dataclass, replace

import numpy as np

__all__ = ['POMDP', 'SolverParams', 'POMCP', 'ParticleBelief', 'Episode', 'run_episode']


# ================================================================================================ problem interface
class POMDP:
    """Interface of a POMDP given as a generative model. Subclass it and implement step(); the rest is optional.

    States, actions and observations can be any Python values; actions and observations must be hashable (they
    key the search tree), states need not be.

    actions             a sequence of actions, or a method actions(s) returning the actions legal in state s
    step(s, a, rng)     sample (s2, o, r, done) ~ T(s2 | s, a), Z(o | s2, a), R(s, a); done ends the episode.
                        Draw all randomness from rng (a numpy Generator), so that runs are reproducible.
    leaf_value(s)       estimated return from s, used where the tree stops (a new node, or the depth limit). The
                        default is a random rollout of SolverParams.rollout_depth steps; a domain heuristic (the
                        cost-to-go of a fully observed agent, say) is usually much better.
    rollout_action(s, rng)   the action of the default rollout (uniform over the legal actions)
    obs_likelihood(s2, a, o, o_sim)   P(o | s2, a), used only by ParticleBelief. o is the observation received,
                        o_sim the one step() produced on the particle's own transition. The default, o == o_sim,
                        is the rejection update of the original POMCP; override it with a soft likelihood when
                        observations rarely repeat exactly.
    """
    actions = ()

    def step(self, s, a, rng):
        raise NotImplementedError

    def legal(self, s):
        return self.actions(s) if callable(self.actions) else self.actions

    def rollout_action(self, s, rng):
        acts = self.legal(s)
        return acts[int(rng.integers(len(acts)))]

    def obs_likelihood(self, s2, a, o, o_sim):
        return float(o == o_sim)

    # leaf_value is looked up with getattr: a subclass that defines it replaces the rollout


# ======================================================================================================== solver
@dataclass(frozen=True)
class SolverParams:
    """Parameters of the search. All have defaults; override any of them with replace(p, name=value), or as keyword
    arguments of POMCP(model, params, name=value)."""
    n_sims: int = 1000              # simulations per decision (the main cost: time grows linearly with it)
    depth: int = 10                 # maximum depth of the tree, in actions; the leaf value is used below it
    c: float = 1.0                  # UCB1 exploration constant, in the units of the reward (about the Q range)
    gamma: float = 0.95             # discount factor
    max_backup_after: int = 0       # 0: mean backups (original POMCP). k > 0: once an observation node has k visits,
                                    # back up the value of its best action instead of the mean (MaxUCT; Keller and
                                    # Helmert, 2013). Helps when exploration drags every Q toward the same number.
    rollout_depth: int = 20         # length of the default random rollout (models without leaf_value)

    def with_(self, **kw):
        return replace(self, **kw)


class _Obs:
    """Observation node (a history ending in an observation): visit count and its action edges."""
    __slots__ = ('N', 'a')

    def __init__(self):
        self.N, self.a = 0, None        # a: {action: _Edge}, created on the first simulation through the node


class _Edge:
    """Action edge (h, a): visit count N, mean return Q, and the child observation nodes by observation."""
    __slots__ = ('N', 'Q', 'ch')

    def __init__(self):
        self.N, self.Q, self.ch = 0, 0.0, {}


class POMCP:
    """Partially observable Monte Carlo planning.

    Each simulation draws a state from the root particles and descends the tree, choosing at every node the action
    that maximizes UCB1,  Q(h, a) + c sqrt(ln N(h) / N(h, a))  (untried actions first, in the order of actions).
    It samples (s2, o, r, done) from the model, follows the child for o, creating it on first sight and valuing it
    with leaf_value(s2), and backs the return up along the path. plan() returns the root action with the largest Q.

    The root belief is supplied as particles at every call, typically by an external filter, so no particles are
    stored in the tree. By default the tree is rebuilt at each decision; call advance(a, o) after acting to keep the
    subtree under the action taken and the observation received for the next plan().
    """

    def __init__(self, model, params=None, rng=None, **overrides):
        self.model = model
        self.p = (params or SolverParams()).with_(**overrides)
        self.rng = rng if rng is not None else np.random.default_rng()
        lv = getattr(model, 'leaf_value', None)
        self._leaf = lv if lv is not None else self._rollout
        self.root, self._keep = None, False

    # ------------------------------------------------------------------------------------------------ public API
    def plan(self, particles):
        """Search from the belief given by particles (a non-empty list of states) and return (action, stats), where
        stats = {action: (N, Q)} for every root action (N visits, Q mean return)."""
        if not self._keep or self.root is None:
            self.root = _Obs()
        self._keep = False
        n = len(particles)
        for _ in range(self.p.n_sims):
            self._simulate(particles[self.rng.integers(n)], self.root, 0)
        stats = {a: (e.N, e.Q) for a, e in self.root.a.items()}
        return max(stats, key=lambda a: stats[a][1]), stats

    def advance(self, a, o):
        """Keep the subtree for action a and observation o as the root of the next plan() (tree reuse). If that
        history was never simulated, the next plan() starts from an empty tree."""
        e = self.root.a.get(a) if self.root is not None and self.root.a else None
        self.root = e.ch.get(o) if e is not None else None
        self._keep = self.root is not None

    # --------------------------------------------------------------------------------------------------- search
    def _simulate(self, s, node, depth):
        p, model = self.p, self.model
        if depth >= p.depth:
            return self._leaf(s)
        if node.a is None:
            node.a = {a: _Edge() for a in model.legal(s)}
        logn = math.log(node.N + 1)
        best, bv = None, -math.inf
        for a, e in node.a.items():
            v = math.inf if e.N == 0 else e.Q + p.c * math.sqrt(logn / e.N)
            if v > bv:
                best, bv = a, v
        e = node.a[best]
        s2, o, r, done = model.step(s, best, self.rng)
        if done:
            ret = r
        elif o not in e.ch:
            e.ch[o] = _Obs()
            ret = r + p.gamma * self._leaf(s2)
        else:
            child = e.ch[o]
            ret = r + p.gamma * self._simulate(s2, child, depth + 1)
            if p.max_backup_after and child.N >= p.max_backup_after:
                ret = r + p.gamma * max(c.Q for c in child.a.values() if c.N > 0)
        node.N += 1
        e.N += 1
        e.Q += (ret - e.Q) / e.N
        return ret

    def _rollout(self, s):
        """Default leaf value: the discounted return of random actions for rollout_depth steps."""
        ret, g = 0.0, 1.0
        for _ in range(self.p.rollout_depth):
            s, _, r, done = self.model.step(s, self.model.rollout_action(s, self.rng), self.rng)
            ret += g * r
            g *= self.p.gamma
            if done:
                break
        return ret


# ======================================================================================================== belief
class ParticleBelief:
    """A belief as an unweighted list of particles (states), updated by the model itself.

    update(model, a, o) moves every particle with model.step (the transition is the proposal), weighs it by
    model.obs_likelihood(s2, a, o, o_sim), and resamples. A small floor on the weights keeps a belief that the
    observation contradicts everywhere from collapsing (it is then resampled uniformly from the moved particles).
    """

    def __init__(self, particles, rng=None, floor=1e-9):
        self.particles = list(particles)
        self.rng = rng if rng is not None else np.random.default_rng()
        self.floor = floor

    def update(self, model, a, o, step_rng=None):
        """step_rng: generator for the particles' transitions (default: the belief's own)."""
        sr = step_rng if step_rng is not None else self.rng
        new, w = [], []
        for s in self.particles:
            s2, o_sim, _, _ = model.step(s, a, sr)
            new.append(s2)
            w.append(model.obs_likelihood(s2, a, o, o_sim) + self.floor)
        w = np.array(w) / sum(w)
        self.particles = [new[k] for k in self.rng.choice(len(new), size=len(new), p=w)]
        return self


@dataclass
class Episode:
    done: bool                  # the episode ended (the model's done flag) before max_steps
    steps: int
    ret: float                  # undiscounted return
    trace: list                 # (a, o, r) per step


def run_episode(world, planner, s0, belief=None, max_steps=100, rng=None, step_rng=None, observed=False):
    """Closed-loop test without a robot: the true state s0 evolves in world (a POMDP, possibly noisier than the
    planner's model), the planner plans from belief.particles, and the belief is updated with planner.model.

    rng: generator of the world (default: a new one); step_rng: generator of the belief's transitions (default: the
    planner's). observed=True plans from the true state (the fully observed baseline)."""
    rng = rng if rng is not None else np.random.default_rng()
    step_rng = step_rng if step_rng is not None else planner.rng
    s, ret, trace = s0, 0.0, []
    for t in range(max_steps):
        a, _ = planner.plan([s] if observed or belief is None else belief.particles)
        s, o, r, done = world.step(s, a, rng)
        ret += r
        trace.append((a, o, r))
        if done:
            return Episode(True, t + 1, ret, trace)
        if belief is not None:
            belief.update(planner.model, a, o, step_rng)
    return Episode(False, max_steps, ret, trace)
