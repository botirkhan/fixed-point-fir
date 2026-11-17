"""Multi-seed regression: Python bit-exact model vs. RTL in the Vivado simulator (xsim).

    python scripts/run_tests.py                 # default 16-tap Q1.15 config, 8 seeds
    python scripts/run_tests.py --seeds 20
    python scripts/run_tests.py --taps 15       # odd-length filter (exercises the middle tap)
    python scripts/run_tests.py --taps 24 --dw 12 --cw 18 --ow 14

Each seed gets fresh randomized stimulus and its own valid/ready throttling; seed 0 always
runs at full throughput. Vivado's bin directory must be on PATH, or set XILINX_VIVADO.
"""
from __future__ import annotations

import argparse
import os
import random
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PY = sys.executable


def find_tool(name: str) -> str:
    exe = f"{name}.bat" if os.name == "nt" else name
    if os.environ.get("XILINX_VIVADO"):
        cand = Path(os.environ["XILINX_VIVADO"]) / "bin" / exe
        if cand.exists():
            return str(cand)
    found = shutil.which(exe) or shutil.which(name)
    if found:
        return found
    for base in (Path("C:/AMDDesignTools"), Path("C:/Xilinx"), Path("/tools/Xilinx"), Path("/opt/Xilinx")):
        hits = sorted(base.glob(f"*/Vivado/bin/{exe}")) + sorted(base.glob(f"Vivado/*/bin/{exe}"))
        if hits:
            return str(hits[-1])
    sys.exit(f"cannot find {name}: add Vivado's bin directory to PATH or set XILINX_VIVADO")


def run(cmd, cwd: Path, log: Path) -> str:
    args = [str(c) for c in cmd]
    if os.name == "nt" and args[0].lower().endswith(".bat"):
        # cmd.exe splits unquoted batch arguments on '=', which breaks "-testplusarg seed=3".
        args = " ".join(f'"{a}"' for a in args)
    proc = subprocess.run(args, cwd=cwd, capture_output=True, text=True)
    out = proc.stdout + proc.stderr
    log.write_text(out)
    if proc.returncode != 0:
        print(out[-3000:])
        sys.exit(f"command failed: {' '.join(map(str, cmd))} (log: {log})")
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--taps", type=int, default=16)
    ap.add_argument("--dw", type=int, default=16)
    ap.add_argument("--cw", type=int, default=16)
    ap.add_argument("--ow", type=int, default=16)
    ap.add_argument("--cutoff", type=float, default=0.1)
    ap.add_argument("--build-dir", type=Path, default=None, help="default: <repo>/build")
    args = ap.parse_args()

    cfg = ["--taps", args.taps, "--dw", args.dw, "--cw", args.cw, "--ow", args.ow, "--cutoff", args.cutoff]
    tag = f"t{args.taps}_d{args.dw}_c{args.cw}_o{args.ow}"
    build = (args.build_dir or ROOT / "build") / tag
    if os.name == "nt" and args.build_dir is None and len(str(build)) > 90:
        # xelab's generated C objects nest deep under the build dir; on Windows the
        # compile step fails silently once the path passes MAX_PATH (260 chars).
        build = Path(tempfile.gettempdir()) / "fir_build" / tag
        print(f"note: repo path is long, building in {build}")
    build.mkdir(parents=True, exist_ok=True)

    # Coefficient package for this configuration (kept out of rtl/ so the committed one is untouched).
    pkg = build / "fir_coeffs_pkg.sv"
    run([PY, ROOT / "model" / "gen_coeffs.py", *cfg, "--out", pkg], ROOT, build / "gen_coeffs.log")

    xvlog, xelab, xsim = find_tool("xvlog"), find_tool("xelab"), find_tool("xsim")
    sources = [pkg, ROOT / "rtl" / "fir_symmetric.sv", ROOT / "tb" / "tb_fir.sv"]
    run([xvlog, "-sv", *sources], build, build / "run_xvlog.log")
    run([xelab, "tb_fir", "-s", "tb_fir_snap", "-timescale", "1ns/1ps"], build, build / "run_xelab.log")

    results = []
    for seed in range(args.seeds):
        seed_dir = build / f"seed{seed}"
        run([PY, ROOT / "model" / "gen_vectors.py", *cfg, "--seed", seed, "--outdir", seed_dir],
            ROOT, build / f"gen_vectors_{seed}.log")
        rnd = random.Random(seed)
        valid_pct, ready_pct = (100, 100) if seed == 0 else (rnd.randint(20, 100), rnd.randint(20, 100))
        rel = seed_dir.relative_to(build).as_posix()
        out = run([xsim, "tb_fir_snap", "-R",
                   "-testplusarg", f"stim={rel}/stim.hex",
                   "-testplusarg", f"exp={rel}/exp.hex",
                   "-testplusarg", f"seed={seed}",
                   "-testplusarg", f"valid_pct={valid_pct}",
                   "-testplusarg", f"ready_pct={ready_pct}"],
                  build, seed_dir / "run_xsim.log")
        m = re.search(r"RESULT: (PASS|FAIL) samples=(\d+) received=(\d+) errors=(\d+) stall_cycles=(\d+)", out)
        status = m.group(1) if m else "ERROR"
        results.append((seed, status, valid_pct, ready_pct, m))
        detail = (f"{m.group(2)} samples, {m.group(4)} errors, {m.group(5)} stall cycles" if m
                  else f"no RESULT line, see {seed_dir / "run_xsim.log"}")
        print(f"[{status}] seed {seed:2d}  valid {valid_pct:3d}%  ready {ready_pct:3d}%  {detail}")

    passed = sum(1 for r in results if r[1] == "PASS")
    print(f"\n{tag}: {passed}/{len(results)} seeds passed")
    sys.exit(0 if passed == len(results) else 1)


if __name__ == "__main__":
    main()
