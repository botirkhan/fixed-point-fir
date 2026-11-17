// fir_symmetric.sv
//
// Pipelined, parameterized, bit-exact fixed-point FIR filter for linear-phase
// (symmetric) coefficient sets.
//
//   * Symmetric folding: x[n-k] and x[n-(N-1-k)] share coefficient h[k], so they are
//     pre-added first and only NU = ceil(N/2) multipliers are needed instead of N.
//   * Formats: input Q1.(DW-1), coefficients Q1.(CW-1), output Q1.(OW-1).
//   * Full-precision internal path (no intermediate truncation), then one
//     round-half-up step and saturation to OW bits.
//   * valid/ready streaming on both sides. The pipeline advances only when the output
//     register is empty or being read, so back-pressure stalls every stage together.
//
// Stage map (latency = 5 + clog2(NU) cycles from input handshake to output valid):
//   S0  delay line            taps[0..N-1]
//   S1  pre-add               pre[k]  = taps[k] + taps[N-1-k]          (DW+1 bits)
//   S2  multiply              prod[k] = pre[k] * h[k]                  (DW+1+CW bits)
//   S3+ adder tree            one register per level, clog2(NU) levels (AW bits)
//   Sr  round                 (acc + 2^(SH-1)) >>> SH                  (AW+1 bits)
//   Ss  saturate              m_data                                   (OW bits)
//
// S1/S2 are written to map onto the DSP48E1 pre-adder (AD) and multiplier (M) registers.

module fir_symmetric #(
  parameter int TAPS = fir_coeffs_pkg::TAPS,
  parameter int DW   = fir_coeffs_pkg::DW,
  parameter int CW   = fir_coeffs_pkg::CW,
  parameter int OW   = fir_coeffs_pkg::OW,
  // NU coefficients packed with h[0] in bits [CW-1:0]
  parameter logic [((TAPS+1)/2)*CW-1:0] COEFS = fir_coeffs_pkg::COEFS
) (
  input  logic                 clk,
  input  logic                 rst_n,

  input  logic                 s_valid,
  output logic                 s_ready,
  input  logic signed [DW-1:0] s_data,

  output logic                 m_valid,
  input  logic                 m_ready,
  output logic signed [OW-1:0] m_data
);

  localparam int NU  = (TAPS + 1) / 2;       // unique coefficients after folding
  localparam int L   = $clog2(NU);           // adder-tree levels
  localparam int NP  = 1 << L;               // tree inputs, padded to a power of two
  localparam int PW  = DW + 1;               // pre-add width
  localparam int MW  = PW + CW;              // full product width
  localparam int AW  = MW + L;               // accumulator width: cannot overflow
  localparam int SH  = (DW - 1) + (CW - 1) - (OW - 1);  // fractional bits to drop
  localparam int DEPTH = 5 + L;              // valid-pipeline length

  // synthesis translate_off
  initial begin
    if (TAPS < 4) $fatal(1, "fir_symmetric: TAPS must be >= 4");
    if (SH < 1)   $fatal(1, "fir_symmetric: OW leaves no fractional bits to round");
  end
  // synthesis translate_on

  // ---------------------------------------------------------------------------
  // Handshake: one global enable. Data moves when the output slot is free or
  // the consumer is taking it this cycle.
  // ---------------------------------------------------------------------------
  logic ce;
  logic accept;
  logic [DEPTH-1:0] vld;

  assign ce      = !m_valid || m_ready;
  assign s_ready = ce;
  assign accept  = s_valid && ce;
  assign m_valid = vld[DEPTH-1];

  always_ff @(posedge clk) begin
    if (!rst_n)  vld <= '0;
    else if (ce) vld <= {vld[DEPTH-2:0], accept};
  end

  // ---------------------------------------------------------------------------
  // Coefficients, padded with zeros up to NP entries
  // ---------------------------------------------------------------------------
  logic signed [CW-1:0] coef [NP];
  for (genvar k = 0; k < NP; k++) begin : g_coef
    if (k < NU) begin : g_real
      assign coef[k] = $signed(COEFS[k*CW +: CW]);
    end else begin : g_pad
      assign coef[k] = '0;
    end
  end

  // ---------------------------------------------------------------------------
  // S0: delay line. Reset to zero so the first outputs match a filter that
  // starts from rest. taps[0] is the newest sample.
  // ---------------------------------------------------------------------------
  logic signed [DW-1:0] taps [TAPS];

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      for (int i = 0; i < TAPS; i++) taps[i] <= '0;
    end else if (accept) begin
      taps[0] <= s_data;
      for (int i = 1; i < TAPS; i++) taps[i] <= taps[i-1];
    end
  end

  // ---------------------------------------------------------------------------
  // S1: symmetric pre-add. S2: multiply. Datapath registers carry no reset;
  // the valid pipeline qualifies them.
  // ---------------------------------------------------------------------------
  logic signed [PW-1:0] pre  [NP];
  logic signed [MW-1:0] prod [NP];

  always_ff @(posedge clk) begin
    if (ce) begin
      for (int k = 0; k < NP; k++) begin
        if (k >= NU)                pre[k] <= '0;
        else if (2*k == TAPS - 1)   pre[k] <= taps[k];                 // odd N: middle tap
        else                        pre[k] <= taps[k] + taps[TAPS-1-k];
      end
    end
  end

  always_ff @(posedge clk) begin
    if (ce) begin
      for (int k = 0; k < NP; k++) prod[k] <= pre[k] * coef[k];
    end
  end

  // ---------------------------------------------------------------------------
  // S3..: registered binary adder tree, full precision
  // ---------------------------------------------------------------------------
  for (genvar l = 0; l < L; l++) begin : g_lvl
    localparam int NOUT = NP >> (l + 1);
    logic signed [AW-1:0] sum [NOUT];

    if (l == 0) begin : g_first
      always_ff @(posedge clk) begin
        if (ce) for (int j = 0; j < NOUT; j++) sum[j] <= prod[2*j] + prod[2*j+1];
      end
    end else begin : g_next
      always_ff @(posedge clk) begin
        if (ce) for (int j = 0; j < NOUT; j++) sum[j] <= g_lvl[l-1].sum[2*j] + g_lvl[l-1].sum[2*j+1];
      end
    end
  end

  logic signed [AW-1:0] acc;
  assign acc = g_lvl[L-1].sum[0];

  // ---------------------------------------------------------------------------
  // Round stage: round half up and drop SH fractional bits (registered, so the
  // wide carry chain does not share a cycle with saturation).
  // ---------------------------------------------------------------------------
  localparam logic signed [AW:0] HALF = (AW+1)'(1) <<< (SH - 1);

  logic signed [AW:0] rounded;            // AW+1 bits: the rounding add cannot overflow
  always_ff @(posedge clk) begin
    if (ce) rounded <= (acc + HALF) >>> SH;
  end

  // ---------------------------------------------------------------------------
  // Saturate stage: the value fits in OW bits exactly when every bit above the
  // output sign bit is a copy of it, so overflow is a reduction, not a compare.
  // ---------------------------------------------------------------------------
  logic [AW-OW+1:0] upper;
  logic             overflow;
  assign upper    = rounded[AW:OW-1];
  assign overflow = !((&upper) || !(|upper));

  always_ff @(posedge clk) begin
    if (ce) begin
      if (overflow) m_data <= rounded[AW] ? {1'b1, {(OW-1){1'b0}}}    // -2^(OW-1)
                                          : {1'b0, {(OW-1){1'b1}}};   //  2^(OW-1)-1
      else          m_data <= rounded[OW-1:0];
    end
  end

endmodule
