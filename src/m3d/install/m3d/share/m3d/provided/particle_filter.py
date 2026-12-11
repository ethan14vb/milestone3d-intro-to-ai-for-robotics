"""A general particle filter (sequential importance resampling) for any model given by its transition and
observation functions.

The library knows nothing about robots or maps. A problem is described by a class that implements FilterModel:

    class MyModel(FilterModel):
        def transition(self, P, u, rng): ...      # move the particles P by the control u, in place      REQUIRED
        def likelihood(self, P, z): ...           # -> array of P(z | particle), one per particle        REQUIRED
        def valid(self, P): ...                   # optional: False where a particle cannot be (inside a wall)
        def recover(self, P, w, rng): ...         # optional: new particles when z rules out all of them

    pf = ParticleFilter(MyModel(), {'x': x0, 'y': y0}, rng=np.random.default_rng(0))
    pf.predict(u)                 # after every control (every odometry message)
    ok = pf.update(z)             # after every observation; False when the belief had to be recovered
    x, y = pf.mean('x', 'y')

The particles are a dict of NumPy arrays of equal length (one array per state variable), so a model updates all the
particles at once. The same model can serve as the POMDP of the planner (pomcp.py) for its transition and
observation parts; the filter only needs the two vectorized functions above.

Self-test: python3 examples/corridor.py (a robot localized in a 1-D corridor with doors)."""
import numpy as np


class FilterModel:
    """Interface of the filter's model. Subclass it and implement transition() and likelihood()."""

    def transition(self, P, u, rng):
        """Sample x' ~ T(. | x, u) for every particle: change the arrays of P in place (P['x'] += ...)."""
        raise NotImplementedError

    def likelihood(self, P, z):
        """P(z | x) for every particle, as an array of non-negative numbers (they need not sum to 1)."""
        raise NotImplementedError

    def valid(self, P):
        """Boolean array: False for particles in impossible states. Their weight is set to 0 at every update."""
        return np.ones(len(next(iter(P.values()))), bool)

    def recover(self, P, w, rng):
        """Called when an observation gives weight 0 to every particle. Return the new particles (a dict like P);
        their weights become uniform over the valid ones. Default: keep the particles."""
        return P


class ParticleFilter:
    """Weighted particles P (dict of arrays) with weights w (sum 1).

    resample_below: resample (systematic) when the effective sample size 1 / sum(w^2) falls below this fraction
    of the number of particles."""

    def __init__(self, model, particles, rng=None, resample_below=0.5):
        self.model = model
        self.rng = rng if rng is not None else np.random.default_rng()
        self.resample_below = resample_below
        self.P = {k: np.asarray(v, float).copy() for k, v in particles.items()}
        self.n = len(next(iter(self.P.values())))
        self.w = np.full(self.n, 1.0 / self.n)

    # --- the two steps of the filter
    def predict(self, u):
        """Motion update: every particle is moved by the model's transition with control u."""
        self.model.transition(self.P, u, self.rng)

    def update(self, z):
        """Measurement update: w *= P(z | x), zero for invalid particles, normalize, and resample when the effective
        sample size is low. Returns False when no particle explained z (the model's recover() was then used)."""
        w = self.w * self.model.likelihood(self.P, z) * self.model.valid(self.P)
        s = w.sum()
        if s < 1e-12 or not np.isfinite(s):
            self.P = self.model.recover(self.P, self.w, self.rng)
            self.w = self.model.valid(self.P).astype(float)
            self.w /= max(self.w.sum(), 1e-12)
            return False
        self.w = w / s
        if self.ess() < self.resample_below * self.n:
            self.resample()
        return True

    def resample(self):
        """Systematic resampling: n evenly spaced picks from one random offset; the weights become uniform."""
        u = (self.rng.random() + np.arange(self.n)) / self.n
        k = np.minimum(np.searchsorted(np.cumsum(self.w), u), self.n - 1)
        self.P = {key: v[k] for key, v in self.P.items()}
        self.w = np.full(self.n, 1.0 / self.n)

    def replace(self, **arrays):
        """Set state variables directly (for a pose fixed by a landmark), with uniform weights."""
        for k, v in arrays.items():
            self.P[k] = np.broadcast_to(np.asarray(v, float), (self.n,)).copy()
        self.w = np.full(self.n, 1.0 / self.n)

    # --- summaries of the belief
    def ess(self):
        """Effective sample size 1 / sum(w^2): n for uniform weights, 1 when one particle has all the weight."""
        return 1.0 / float(np.sum(self.w ** 2))

    def mean(self, *keys):
        """Weighted mean of the named variables, as a tuple (one value when one key is given)."""
        m = tuple(float(self.w @ self.P[k]) for k in keys)
        return m[0] if len(m) == 1 else m

    def spread(self, *keys):
        """RMS distance of the particles from their mean, over the named variables (for 'x', 'y': a radius)."""
        m = self.mean(*keys)
        m = m if isinstance(m, tuple) else (m,)
        return float(np.sqrt(self.w @ sum((self.P[k] - c) ** 2 for k, c in zip(keys, m))))

    def mass(self, mask):
        """Probability of the event given as a boolean array over the particles (e.g. 'in the doorway')."""
        return float(self.w[mask].sum())

    def histogram(self, index, shape):
        """Weight per bin, given each particle's bin as a tuple of index arrays (e.g. its grid cell (i, j))."""
        h = np.zeros(shape)
        np.add.at(h, index, self.w)
        return h

    def mode(self, index, shape):
        """The bin with the most weight (e.g. the most likely grid cell), as a tuple of ints."""
        h = self.histogram(index, shape)
        return tuple(int(v) for v in np.unravel_index(int(np.argmax(h)), h.shape))

    def sample(self, k):
        """Indices of k particles drawn with replacement in proportion to their weights (to seed a planner)."""
        return self.rng.choice(self.n, size=k, p=self.w)
