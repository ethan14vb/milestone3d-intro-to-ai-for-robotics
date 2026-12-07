"""The smallest complete use of particle_filter.py: a robot in a 10 m corridor with three doors, which knows only
the distance it drives (with noise) and whether it is beside a door (a sensor that is wrong 10% of the time).

    python3 examples/corridor.py

The model implements the two required functions of FilterModel: transition() moves every particle by the distance
driven plus noise, likelihood() scores the door reading at every particle. At the start the robot could be anywhere;
after a few doors the belief has one peak, at the true position."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from particle_filter import FilterModel, ParticleFilter              # noqa: E402

DOORS = [(1.0, 1.6), (3.0, 3.6), (7.0, 7.6)]   # m, along the corridor
P_RIGHT = 0.9                                  # the door sensor is right 90% of the time
SIGMA = 0.05                                   # m of odometry noise per step


def at_door(x):
    return np.any([(x >= a) & (x <= b) for a, b in DOORS], axis=0)


class Corridor(FilterModel):
    def transition(self, P, u, rng):
        P['x'] += u + SIGMA * rng.standard_normal(len(P['x']))

    def likelihood(self, P, z):
        return np.where(at_door(P['x']) == z, P_RIGHT, 1 - P_RIGHT)

    def valid(self, P):
        return (P['x'] >= 0.0) & (P['x'] <= 10.0)


def main():
    rng = np.random.default_rng(1)
    pf = ParticleFilter(Corridor(), {'x': rng.uniform(0, 10, 2000)}, rng=rng)
    x = 0.5                                                         # the true position
    for k in range(40):
        x += 0.2 + SIGMA * rng.standard_normal()
        z = bool(at_door(np.array([x]))[0]) == (rng.random() < P_RIGHT)   # a noisy door reading
        pf.predict(0.2)
        pf.update(z)
        if k % 5 == 4:
            print(f'step {k + 1:2d}  true x = {x:5.2f}  estimate = {pf.mean("x"):5.2f}  '
                  f'spread = {pf.spread("x"):4.2f}  ESS = {pf.ess():6.1f}')


if __name__ == '__main__':
    main()
