"""Generate a stimulus stream and the bit-exact expected output for one regression seed.

The stream concatenates directed corner cases and randomized sections; the filter state
is never reset between sections, exactly as the RTL sees it.

    python model/gen_vectors.py --seed 3 --outdir build/seed3
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from fir_model import FirConfig, design_lowpass, fir_fixed, quantize_coefs, to_hex, unfold


def build_stimulus(cfg: FirConfig, coefs_half: np.ndarray, rng: np.random.Generator):
    n = cfg.taps
    lo, hi = cfg.x_min, cfg.x_max
    flush = np.zeros(n + 4, np.int64)
    sections: list[tuple[str, np.ndarray]] = []

    def add(name, data):
        sections.append((name, np.asarray(data, np.int64)))

    # Impulses: output must reproduce the coefficients (scaled and rounded).
    add("impulse_pos", np.concatenate([[hi], flush]))
    add("impulse_neg", np.concatenate([[lo], flush]))  # -2^(DW-1): largest-magnitude pre-add
    # Full-scale steps settle to DC gain * full scale.
    add("step_pos", np.full(3 * n, hi))
    add("step_neg", np.full(3 * n, lo))
    add("step_flush", flush)

    # Worst-case overflow: every tap sees full scale with the sign of its coefficient,
    # so the accumulator reaches sum|h| * full scale and the output must saturate.
    sign = np.where(unfold(coefs_half, n) >= 0, 1, -1)
    window_pos = np.where(sign[::-1] > 0, hi, lo)  # oldest sample first
    window_neg = np.where(sign[::-1] > 0, lo, hi)
    add("overflow_pos", np.tile(window_pos, 4))
    add("overflow_neg", np.tile(window_neg, 4))
    add("alternating_fs", np.tile([hi, lo], 2 * n))

    # Randomized sections (vary per seed).
    add("random_full_scale", rng.integers(lo, hi + 1, 2000))
    add("random_small", rng.integers(-16, 17, 500))  # rounding near zero
    t = np.arange(1500)
    amp = rng.uniform(0.6, 0.99)
    chirp = amp * np.sin(np.pi * 0.5 * t * t / len(t))  # sweeps 0 -> 0.5 fs
    add("chirp", np.clip(np.round(chirp * hi), lo, hi))
    add("random_bursts", np.where(rng.random(800) < 0.1, rng.choice([lo, hi], 800), 0))
    return sections


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--taps", type=int, default=16)
    ap.add_argument("--dw", type=int, default=16)
    ap.add_argument("--cw", type=int, default=16)
    ap.add_argument("--ow", type=int, default=16)
    ap.add_argument("--cutoff", type=float, default=0.1)
    ap.add_argument("--outdir", type=Path, required=True)
    args = ap.parse_args()

    cfg = FirConfig(args.taps, args.dw, args.cw, args.ow)
    coefs = quantize_coefs(design_lowpass(cfg.taps, args.cutoff), cfg.cw)
    rng = np.random.default_rng(args.seed)
    sections = build_stimulus(cfg, coefs, rng)
    x = np.concatenate([s for _, s in sections])
    y, sat = fir_fixed(x, coefs, cfg)

    # The directed overflow sections must really exercise saturation.
    if not sat.any() or not (y == cfg.y_max).any() or not (y == cfg.y_min).any():
        raise SystemExit("stimulus failed to drive the output into both saturation limits")

    args.outdir.mkdir(parents=True, exist_ok=True)
    (args.outdir / "stim.hex").write_text("\n".join(to_hex(x, cfg.dw)) + "\n")
    (args.outdir / "exp.hex").write_text("\n".join(to_hex(y, cfg.ow)) + "\n")
    summary = {
        "seed": args.seed,
        "samples": int(len(x)),
        "saturated_samples": int(sat.sum()),
        "sections": {name: int(len(s)) for name, s in sections},
    }
    (args.outdir / "vectors.json").write_text(json.dumps(summary, indent=2))
    print(f"seed {args.seed}: {len(x)} samples, {int(sat.sum())} saturated -> {args.outdir}")


if __name__ == "__main__":
    main()
