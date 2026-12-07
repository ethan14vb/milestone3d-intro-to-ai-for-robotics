"""The tiger problem (Kaelbling, Littman and Cassandra, 1998) with the general solver: the smallest complete use of
pomcp.py. Only step() is written; the leaf value is the default random rollout, the belief update the default
rejection update, and the tree is kept between decisions with advance().

    python3 examples/tiger.py
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from pomcp import POMDP, POMCP, SolverParams, ParticleBelief   # noqa: E402

LEFT, RIGHT = 0, 1                      # where the tiger is (the state)


class Tiger(POMDP):
    actions = ['listen', 'open-left', 'open-right']

    def __init__(self, accuracy=0.85):
        self.accuracy = accuracy

    def step(self, s, a, rng):
        if a == 'listen':
            hear = s if rng.random() < self.accuracy else 1 - s
            return s, ('hear-left', 'hear-right')[hear], -1.0, False
        opened = LEFT if a == 'open-left' else RIGHT
        return s, None, (-100.0 if opened == s else 10.0), True


def episode(seed, params):
    rng = np.random.default_rng(seed)
    model = Tiger()
    planner = POMCP(model, params, rng=np.random.default_rng(seed + 1000))
    s = int(rng.integers(2))
    belief = ParticleBelief([LEFT, RIGHT] * 250, rng)
    listens = 0
    while True:
        a, stats = planner.plan(belief.particles)
        s2, o, r, done = model.step(s, a, rng)
        if done:
            return listens, r
        listens += 1
        belief.update(model, a, o)
        planner.advance(a, o)


if __name__ == '__main__':
    p = SolverParams(n_sims=2000, depth=8, c=100.0, gamma=0.95)
    res = [episode(k, p) for k in range(100)]
    print(f'100 episodes: mean listens {np.mean([r[0] for r in res]):.1f}, '
          f'correct door {np.mean([r[1] > 0 for r in res]):.0%}, mean final reward {np.mean([r[1] for r in res]):.1f}')
