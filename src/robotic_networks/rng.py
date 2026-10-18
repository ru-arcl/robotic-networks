"""A tiny portable random number generator (mulberry32).

The browser demo (``docs/js/engine.js``) implements the same generator, so a
seed produces bit-identical instances in Python and JavaScript. Every output is
an unsigned 32-bit integer divided by 2**32, which is exact in IEEE doubles.
Large experiments use NumPy's generator instead (see ``instance.py``).
"""

from __future__ import annotations

_MASK = 0xFFFFFFFF


def _imul(a: int, b: int) -> int:
    return (a * b) & _MASK


class Mulberry32:
    """mulberry32 by Tommy Ettinger; matches the usual JavaScript one-liner."""

    def __init__(self, seed: int) -> None:
        self.state = int(seed) & _MASK

    def next_u32(self) -> int:
        self.state = (self.state + 0x6D2B79F5) & _MASK
        t = self.state
        t = _imul(t ^ (t >> 15), t | 1)
        t = ((t + _imul(t ^ (t >> 7), t | 61)) & _MASK) ^ t
        return (t ^ (t >> 14)) & _MASK

    def random(self) -> float:
        """A float in [0, 1)."""
        return self.next_u32() / 4294967296.0
