// tb_fir.sv -- self-checking, bit-exact testbench for fir_symmetric.
//
// Reads the stimulus and the expected output produced by model/gen_vectors.py,
// drives the input with random valid gaps, applies random back-pressure on the
// output, and requires every output sample to match the Python model bit for bit.
//
// Plusargs:
//   +stim=<file>  +exp=<file>   hex vector files (default stim.hex / exp.hex)
//   +seed=<n>                   seed for the handshake randomization
//   +valid_pct=<0..100>         probability the source offers a sample each cycle
//   +ready_pct=<0..100>         probability the sink accepts a sample each cycle
`timescale 1ns/1ps

module tb_fir;

  localparam int DW = fir_coeffs_pkg::DW;
  localparam int OW = fir_coeffs_pkg::OW;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  logic                 s_valid = 1'b0;
  logic                 s_ready;
  logic signed [DW-1:0] s_data  = '0;
  logic                 m_valid;
  logic                 m_ready = 1'b0;
  logic signed [OW-1:0] m_data;

  fir_symmetric dut (
    .clk, .rst_n,
    .s_valid, .s_ready, .s_data,
    .m_valid, .m_ready, .m_data
  );

  // ---------------------------------------------------------------- vectors
  logic [DW-1:0] stim_q [$];
  logic [OW-1:0] exp_q  [$];

  int unsigned seed;
  int          valid_pct, ready_pct;
  int unsigned drv_rng, chk_rng;
  int          stim_idx = 0;
  int          received = 0;
  int          errors   = 0;
  longint      stall_cycles = 0;

  function automatic int unsigned xorshift32(int unsigned s);
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
  endfunction

  task automatic load_hex(input string path, input int width, output logic [31:0] vals [$]);
    int fd, r;
    logic [31:0] v;
    fd = $fopen(path, "r");
    if (fd == 0) $fatal(1, "cannot open %s", path);
    while (!$feof(fd)) begin
      r = $fscanf(fd, "%h\n", v);
      if (r == 1) vals.push_back(v);
    end
    $fclose(fd);
  endtask

  initial begin
    string stim_file, exp_file;
    logic [31:0] tmp [$];

    if (!$value$plusargs("stim=%s", stim_file)) stim_file = "stim.hex";
    if (!$value$plusargs("exp=%s",  exp_file))  exp_file  = "exp.hex";
    if (!$value$plusargs("seed=%d", seed))      seed      = 1;
    if (!$value$plusargs("valid_pct=%d", valid_pct)) valid_pct = 100;
    if (!$value$plusargs("ready_pct=%d", ready_pct)) ready_pct = 100;
    if (valid_pct < 1) valid_pct = 1;
    if (ready_pct < 1) ready_pct = 1;
    drv_rng = (seed * 32'd2654435761) | 32'd1;
    chk_rng = (seed ^ 32'h9E3779B9)   | 32'd1;

    load_hex(stim_file, DW, tmp);
    foreach (tmp[i]) stim_q.push_back(tmp[i][DW-1:0]);
    tmp.delete();
    load_hex(exp_file, OW, tmp);
    foreach (tmp[i]) exp_q.push_back(tmp[i][OW-1:0]);
    if (stim_q.size() != exp_q.size() || stim_q.size() == 0)
      $fatal(1, "vector files disagree: %0d stimulus vs %0d expected", stim_q.size(), exp_q.size());

    $display("tb_fir: %0d samples, TAPS=%0d DW=%0d CW=%0d OW=%0d, seed=%0d valid=%0d%% ready=%0d%%",
             stim_q.size(), fir_coeffs_pkg::TAPS, DW, fir_coeffs_pkg::CW, OW,
             seed, valid_pct, ready_pct);

    repeat (5) @(posedge clk);
    rst_n <= 1'b1;
  end

  // ---------------------------------------------------------------- source
  // AXI-stream style: once valid is raised it holds data until accepted.
  always @(posedge clk) begin
    if (!rst_n) begin
      s_valid <= 1'b0;
    end else if (!s_valid || s_ready) begin
      drv_rng = xorshift32(drv_rng);
      if (stim_idx < stim_q.size() && (drv_rng % 100) < valid_pct) begin
        s_valid <= 1'b1;
        s_data  <= stim_q[stim_idx];
        stim_idx++;
      end else begin
        s_valid <= 1'b0;
      end
    end
  end

  // ---------------------------------------------------------------- sink + checker
  logic          prev_stall = 1'b0;
  logic [OW-1:0] prev_data;

  always @(posedge clk) begin
    if (rst_n) begin
      // Output must hold steady while stalled.
      if (prev_stall && (!m_valid || m_data !== prev_data)) begin
        errors++;
        $error("protocol: output changed while m_ready was low (t=%0t)", $time);
      end

      if (m_valid && m_ready) begin
        if (received >= exp_q.size()) begin
          errors++;
          $error("unexpected extra output sample %0d", received);
        end else if ($isunknown(m_data) || m_data !== exp_q[received]) begin
          errors++;
          if (errors <= 10)
            $error("mismatch at sample %0d: got %h (%0d), expected %h (%0d)",
                   received, m_data, m_data, exp_q[received], $signed(exp_q[received]));
        end
        received++;
      end

      if (m_valid && !m_ready) stall_cycles++;
      prev_stall <= m_valid && !m_ready;
      prev_data  <= m_data;

      chk_rng = xorshift32(chk_rng);
      m_ready <= (chk_rng % 100) < ready_pct;
    end
  end

  // ---------------------------------------------------------------- end of test
  initial begin
    longint timeout, cycles;
    wait (rst_n);
    timeout = longint'(exp_q.size()) * 100 * 100 / (valid_pct * ready_pct) * 4 + 1000;
    cycles  = 0;
    while (received < exp_q.size() && cycles < timeout) begin
      @(posedge clk);
      cycles++;
    end
    if (received < exp_q.size()) begin
      errors++;
      $error("timeout: received %0d of %0d samples", received, exp_q.size());
    end
    repeat (50) @(posedge clk);  // anything extra would be flagged by the checker

    $display("RESULT: %s samples=%0d received=%0d errors=%0d stall_cycles=%0d seed=%0d",
             errors == 0 ? "PASS" : "FAIL", exp_q.size(), received, errors, stall_cycles, seed);
    $finish;
  end

endmodule
