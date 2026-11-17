# Bit-Exact Fixed-Point FIR Filter Datapath

A pipelined, parameterized FIR filter in SystemVerilog, built the way DSP hardware is
usually built: a **bit-exact Python model comes first**, word lengths are chosen from a
quantization-SNR vs. area sweep, and the RTL must match the model **bit for bit** on every
regression seed.

- 16-tap linear-phase low-pass by default (Hamming-windowed sinc, cutoff 0.1·fs)
- Q1.15 input, Q1.15 coefficients, Q1.15 output; all widths are parameters
- **Symmetric-coefficient folding**: pre-add `x[n-k] + x[n-(N-1-k)]`, then multiply, so
  16 taps need **8 multipliers** instead of 16 (odd lengths supported via a middle tap)
- Full-precision internal path, then a single **round-half-up** step and **saturation**
- **valid/ready** streaming on input and output, with back-pressure through the whole pipeline
- Bit-exact **Python/NumPy** model, word-length sweep, and multi-seed **xsim** regression

## Datapath

```
             S0            S1             S2              S3..S(2+L)          S(3+L)
 s_data ─► delay line ─► pre-add ─────► multiply ─────► registered ──────► round + sat ─► m_data
           taps[0..N-1]  taps[k]+       pre[k]*h[k]     adder tree         (acc+2^(SH-1))>>>SH
                         taps[N-1-k]                    (L = clog2(NU))    clamp to OW bits
 widths:   DW            DW+1           DW+1+CW         DW+1+CW+L          OW
 default:  16            17             33              36                 16
```

| Quantity | Formula | Default |
|---|---|---|
| Unique coefficients `NU` | `ceil(N/2)` | 8 |
| Pre-add width | `DW+1` | 17 |
| Product width | `DW+1+CW` | 33 |
| Accumulator width | `DW+1+CW+clog2(NU)`: cannot overflow | 36 |
| Bits dropped by rounding `SH` | `(DW-1)+(CW-1)-(OW-1)` | 15 |
| Latency (input handshake to `m_valid`) | `5 + clog2(NU)` cycles | 8 |
| Throughput | 1 sample/clock when `m_ready` is high | |

The pre-add and multiply stages are written to map onto the DSP48E1 pre-adder (AD) and
multiplier (M) registers: a 17-bit pre-add fits the 25-bit A/D port and a 16-bit
coefficient fits the 18-bit B port, so each folded tap uses one DSP slice.

**Handshake.** One global enable, `ce = !m_valid || m_ready`, advances every stage, and
`s_ready = ce`. When the consumer stalls, the whole pipeline holds its state and the output
stays stable, which the testbench checks every cycle. `s_ready` therefore depends
combinationally on `m_ready`; adding a skid buffer would break that path if a design needs
registered ready signals.

## Bit-exact model

[`model/fir_model.py`](model/fir_model.py) performs the same integer operations in the same
order as the RTL (pre-add, full-width multiply, exact sum, `(acc + 2^(SH-1)) >> SH`,
clamp). Because nothing is approximated, "close enough" is not accepted: the RTL output
must equal the model output exactly.

## Word-length sweep

[`model/wordlength_sweep.py`](model/wordlength_sweep.py) filters a band-limited test signal
for every input/coefficient width pair and compares the result against an ideal
double-precision filter. Excerpt (OW = DW), full tables in
[`docs/wordlength_sweep.md`](docs/wordlength_sweep.md):

| DW \ CW | 10 | 12 | 14 | 16 | 18 |
|---|---|---|---|---|---|
| **12** | 49.4 | 60.3 | 60.8 | 60.7 | 60.8 |
| **14** | 49.7 | 68.8 | 72.6 | 72.6 | 72.8 |
| **16** | 49.7 | 70.8 | 82.8 | 82.2 | 84.9 |
| **18** | 49.7 | 71.0 | 86.6 | 85.3 | 96.7 |

Output SNR in dB. Each extra input bit buys about 6 dB until coefficient quantization sets
the floor, and vice versa. 16/16 reaches about 82 dB, close to the ideal limit for a 16-bit
output, while every multiplier still fits in a single DSP48E1. Going past 18-bit
coefficients or 24-bit inputs would double the DSP count.

## Verification

[`scripts/run_tests.py`](scripts/run_tests.py) runs the regression:

1. generates the coefficient package for the requested configuration,
2. compiles the RTL and testbench with Vivado xsim,
3. for each seed, generates new stimulus with [`model/gen_vectors.py`](model/gen_vectors.py)
   and runs the simulation with random valid gaps and random output back-pressure (seed 0
   runs at full throughput).

Each seed runs about 5,000 samples, with directed corner cases followed by randomized
sections. The filter state is never reset between sections.

| Section | What it targets |
|---|---|
| `impulse_pos` / `impulse_neg` | Output reproduces the coefficients; `-2^15` gives the largest-magnitude pre-add |
| `step_pos` / `step_neg` | DC gain at positive and negative full scale |
| `overflow_pos` / `overflow_neg` | Every tap at full scale with its coefficient's sign, so the sum reaches `sum\|h\|` = 1.05 × full scale and the output **must saturate** at both limits (the generator fails if it does not) |
| `alternating_fs` | ±full scale at fs/2 |
| `random_full_scale`, `random_small` | Full-range random samples, and small values near zero to test rounding |
| `chirp`, `random_bursts` | Frequency sweep from 0 to fs/2, and sparse full-scale impulses |

[`tb/tb_fir.sv`](tb/tb_fir.sv) compares every output sample with the model, flags X values,
reports any output change while stalled, rejects extra samples, and times out if outputs
go missing. Injecting a single wrong expected value makes it report the mismatch and fail.

Regression results (Vivado 2026.1 xsim):

| Configuration | Seeds | Result |
|---|---|---|
| 16 taps, DW=CW=OW=16 (default) | 8 | 8/8 bit-exact, valid 27–100 %, ready 30–100 % |
| 15 taps (odd, middle tap), 16-bit | 4 | 4/4 bit-exact |
| 24 taps, DW=12, CW=18, OW=14 (tree padding, mixed widths) | 4 | 4/4 bit-exact |

## Implementation (Artix-7)

Out-of-context place and route with [`scripts/synth.tcl`](scripts/synth.tcl), Vivado 2026.1,
xc7a100tcsg324-1, default configuration, 4.0 ns clock constraint:

| Resource / metric | Result |
|---|---|
| Timing at 250 MHz | **met**, WNS = +0.125 ns |
| DSP48E1 | 11 |
| Slice LUTs | 24 |
| Flip-flops | 320 |

How Vivado mapped the design (from the synthesis DSP report):

- Each of the **8 folded taps** maps to one DSP48E1 as `(D + A) * B`. The pre-adder (ADREG)
  and multiplier (MREG) registers match RTL stages S1 and S2, and the delay-line
  registers are absorbed into the DSP A/D input registers.
- The adder tree is also mapped to DSPs. The first level uses the post-adder of
  every second tap DSP through the `PCIN` cascade, and the remaining levels use 3 add-only
  DSPs (`PCIN + A:B`). That leaves almost no fabric logic: 24 LUTs, mostly for rounding
  and saturation.
- The first build put rounding and saturation in the same cycle and ran at about 173 MHz
  (a 37-bit carry chain feeding two compares). Splitting it into a registered round stage
  and a saturate stage that only checks whether the upper bits are all copies of the sign
  bit met 250 MHz, at the cost of one extra cycle of latency.

## Running it

Requirements: Python 3.10+ with NumPy, and Vivado (xsim) on `PATH` or `XILINX_VIVADO` set.

```bash
python model/gen_coeffs.py                 # regenerate rtl/fir_coeffs_pkg.sv
python model/wordlength_sweep.py           # regenerate docs/wordlength_sweep.md
python scripts/run_tests.py --seeds 8      # bit-exact regression
python scripts/run_tests.py --taps 15      # any configuration: --taps --dw --cw --ow --cutoff
vivado -mode batch -source scripts/synth.tcl
```

On Windows, xsim's generated C build fails once paths pass the 260-character limit, so
`run_tests.py` builds in the system temp folder when the repository path is long. Use
`--build-dir` to choose a different location.

## Layout

```
rtl/fir_symmetric.sv      pipelined folded FIR, valid/ready, round + saturate
rtl/fir_coeffs_pkg.sv     generated coefficient package (default configuration)
tb/tb_fir.sv              self-checking bit-exact testbench with randomized handshakes
model/fir_model.py        bit-exact NumPy model and float reference
model/gen_coeffs.py       filter design, quantization, SystemVerilog package generator
model/gen_vectors.py      per-seed stimulus and expected output
model/wordlength_sweep.py SNR vs. word length vs. DSP cost
scripts/run_tests.py      multi-seed xsim regression
scripts/synth.tcl         out-of-context Artix-7 synthesis, place and route
```
