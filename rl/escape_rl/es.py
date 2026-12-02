"""Evolution strategy on the actor weights, scoring the policy the way the robot runs it: argmax (008-R13).

PPO scores a policy that samples its actions, and the argmax of the learned logits repeats one refused action
(see the README). The strategy here perturbs the actor weights and keeps what raises the argmax success.

Toolbox (D-19): vectors and numbers in, vectors out. The caller chooses how a candidate is scored.
"""
from typing import List, Sequence, Tuple

import numpy as np


def flatten(layers: Sequence[Tuple[np.ndarray, np.ndarray]]) -> Tuple[np.ndarray, List[Tuple[int, int]]]:
    """`[(W (out, in), b), ...]` to one float32 vector and the (out, in) shapes."""
    vector = np.concatenate([np.concatenate([w.ravel(), b.ravel()]) for w, b in layers]).astype(np.float32)
    return vector, [w.shape for w, _ in layers]


def unflatten(vector: np.ndarray, shapes: Sequence[Tuple[int, int]]) -> List[Tuple[np.ndarray, np.ndarray]]:
    layers, at = [], 0
    for out, inp in shapes:
        w = vector[at:at + out * inp].reshape(out, inp)
        at += out * inp
        layers.append((w, vector[at:at + out]))
        at += out
    if at != vector.size:
        raise ValueError('vector of %d values does not fit shapes %s' % (vector.size, list(shapes)))
    return layers


def greedy_action(layers: Sequence[Tuple[np.ndarray, np.ndarray]], obs: np.ndarray) -> int:
    """Argmax of a tanh network with a linear last layer (the exported actor). Ties go to the lowest index."""
    x = obs
    for w, b in layers[:-1]:
        x = np.tanh(w @ x + b)
    w, b = layers[-1]
    return int(np.argmax(w @ x + b))


def centred_ranks(scores: np.ndarray) -> np.ndarray:
    """Ranks scaled to [-0.5, 0.5]; equal scores share a rank, so a flat batch gives no step."""
    scores = np.asarray(scores, dtype=np.float64)
    ordered = np.sort(scores)
    ranks = 0.5 * (np.searchsorted(ordered, scores, 'left') + np.searchsorted(ordered, scores, 'right') - 1)
    return ranks / max(1, scores.size - 1) - 0.5


class EvolutionStrategy:
    """Antithetic evolution strategy with rank scores and Adam steps (maximises)."""

    def __init__(self, theta: np.ndarray, sigma: float, learning_rate: float, pairs: int, rng: np.random.Generator,
                 weight_decay: float = 0.0):
        self.theta = np.array(theta, dtype=np.float32)
        self.sigma, self.lr, self.pairs, self.rng, self.decay = sigma, learning_rate, pairs, rng, weight_decay
        self._m = np.zeros_like(self.theta)
        self._v = np.zeros_like(self.theta)
        self._t = 0
        self._noise = None

    def ask(self) -> np.ndarray:
        """`2 * pairs` candidates: first all `theta + sigma * e`, then all `theta - sigma * e`."""
        self._noise = self.rng.standard_normal((self.pairs, self.theta.size)).astype(np.float32)
        return np.concatenate([self.theta + self.sigma * self._noise, self.theta - self.sigma * self._noise])

    def tell(self, scores: Sequence[float]) -> None:
        """Takes the scores of the last `ask`, in the same order, and moves `theta` uphill."""
        if self._noise is None or len(scores) != 2 * self.pairs:
            raise ValueError('tell() needs the %d scores of the last ask()' % (2 * self.pairs))
        u = centred_ranks(np.asarray(scores))
        grad = ((u[:self.pairs] - u[self.pairs:]).astype(np.float32) @ self._noise) / (self.pairs * self.sigma)
        self._noise = None
        self._t += 1
        self._m = 0.9 * self._m + 0.1 * grad
        self._v = 0.999 * self._v + 0.001 * grad * grad
        step = (self._m / (1 - 0.9 ** self._t)) / (np.sqrt(self._v / (1 - 0.999 ** self._t)) + 1e-8)
        self.theta = self.theta * (1.0 - self.lr * self.decay) + self.lr * step
