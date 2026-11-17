"""Bit-exact model of the symmetric fixed-point FIR datapath in rtl/fir_symmetric.sv.

Number formats (all two's complement):
  input  x : Q1.(DW-1)   e.g. Q1.15 for DW=16
  coef   h : Q1.(CW-1)
  output y : Q1.(OW-1)

Datapath, per output sample (mirrors the RTL stage by stage):
  1. pre-add   p[k] = x[n-k] + x[n-(N-1-k)]        DW+1 bits (middle tap of odd N: p = x[n-k])
  2. multiply  m[k] = p[k] * h[k]                  DW+1+CW bits
  3. sum       acc  = sum_k m[k]                   DW+1+CW+clog2(NU) bits (cannot overflow)
  4. round     r    = (acc + 2^(SH-1)) >>> SH      round half up, SH = (DW-1)+(CW-1)-(OW-1)
  5. saturate  y    = clamp(r, -2^(OW-1), 2^(OW-1)-1)

Everything here uses exact integer arithmetic, so the RTL must match it bit for bit.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def clog2(n: int) -> int:
    return max(0, (n - 1).bit_length())


@dataclass(frozen=True)
class FirConfig:
    taps: int = 16
    dw: int = 16  # input word length
    cw: int = 16  # coefficient word length
    ow: int = 16  # output word length

    def __post_init__(self):
        if self.taps < 4:
            raise ValueError("taps must be >= 4")
        if self.shift < 1:
            raise ValueError("output must have fewer fractional bits than the product")
        if self.acc_w + 1 > 62:
            raise ValueError("word lengths too large for the int64 model")

    @property
    def nu(self) -> int:
        """Unique coefficients after symmetric folding."""
        return (self.taps + 1) // 2

    @property
    def pre_w(self) -> int:
        return self.dw + 1

    @property
    def prod_w(self) -> int:
        return self.pre_w + self.cw

    @property
    def acc_w(self) -> int:
        return self.prod_w + clog2(self.nu)

    @property
    def shift(self) -> int:
        return (self.dw - 1) + (self.cw - 1) - (self.ow - 1)

    @property
    def x_min(self) -> int:
        return -(1 << (self.dw - 1))

    @property
    def x_max(self) -> int:
        return (1 << (self.dw - 1)) - 1

    @property
    def y_min(self) -> int:
        return -(1 << (self.ow - 1))

    @property
    def y_max(self) -> int:
        return (1 << (self.ow - 1)) - 1


def design_lowpass(taps: int, cutoff: float = 0.1) -> np.ndarray:
    """Hamming-windowed sinc low-pass. cutoff is a fraction of the sample rate (0..0.5).

    Normalised to unity DC gain. Returns all `taps` float coefficients (symmetric).
    """
    n = np.arange(taps) - (taps - 1) / 2.0
    h = 2.0 * cutoff * np.sinc(2.0 * cutoff * n) * np.hamming(taps)
    return h / h.sum()


def quantize_coefs(h: np.ndarray, cw: int) -> np.ndarray:
    """Round float coefficients to Q1.(cw-1) and return the NU unique (folded) values."""
    scale = 1 << (cw - 1)
    q = np.clip(np.round(h * scale), -scale, scale - 1).astype(np.int64)
    taps = len(q)
    if not np.array_equal(q, q[::-1]):
        raise ValueError("coefficients are not symmetric")
    return q[: (taps + 1) // 2]


def unfold(coefs_half: np.ndarray, taps: int) -> np.ndarray:
    """Expand NU folded coefficients back to the full symmetric impulse response."""
    full = np.zeros(taps, np.int64)
    for k, c in enumerate(coefs_half):
        full[k] = c
        full[taps - 1 - k] = c
    return full


def fir_fixed(x: np.ndarray, coefs_half: np.ndarray, cfg: FirConfig):
    """Bit-exact output of the RTL for input stream x (delay line starts at zero).

    Returns (y, saturated) where saturated flags samples that hit the clamp.
    """
    x = np.asarray(x, dtype=np.int64)
    if x.size and (x.min() < cfg.x_min or x.max() > cfg.x_max):
        raise ValueError("input sample out of range for DW")
    n_taps = cfg.taps
    length = len(x)
    xp = np.concatenate([np.zeros(n_taps - 1, np.int64), x])  # xp[m] = x[m - (N-1)]

    acc = np.zeros(length, np.int64)
    for k in range(cfg.nu):
        newer = xp[n_taps - 1 - k : n_taps - 1 - k + length]  # x[n-k]
        if k != n_taps - 1 - k:
            older = xp[k : k + length]  # x[n-(N-1-k)]
            pre = newer + older
        else:
            pre = newer  # middle tap of an odd-length filter
        acc += pre * int(coefs_half[k])

    rounded = (acc + (1 << (cfg.shift - 1))) >> cfg.shift  # >> on int64 is arithmetic
    y = np.clip(rounded, cfg.y_min, cfg.y_max)
    return y, (rounded < cfg.y_min) | (rounded > cfg.y_max)


def fir_float(x: np.ndarray, h: np.ndarray) -> np.ndarray:
    """Ideal double-precision reference: same streaming convention, zero initial state."""
    return np.convolve(np.asarray(x, float), h)[: len(x)]


def to_hex(values: np.ndarray, width: int) -> list[str]:
    mask = (1 << width) - 1
    digits = (width + 3) // 4
    return [format(int(v) & mask, f"0{digits}x") for v in values]
