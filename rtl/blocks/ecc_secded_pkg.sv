// ============================================================================
// ecc_secded.sv — SECDED (single-error-correct, double-error-detect) codec.
// One codec width covers every protected SRAM: narrower words are zero-padded
// to ECC_W ($bits(pri_ctx_t), the widest word). Callers encode on write and
// decode on read; a double-bit error is reported, never corrected.
// ============================================================================
package ecc_secded_pkg;
  import dma_pkg::*;

  // Widest protected structure: PRI fault context {valid,ch,prg_idx,timeout,req}
  localparam int unsigned ECC_W    = $bits(pri_ctx_t);
  localparam int unsigned ECC_P    = $clog2(ECC_W) + 1;  // Hamming check bits
  localparam int unsigned ECC_BITS = ECC_P + 1;          // + overall parity
  localparam int unsigned ECC_N    = (1 << ECC_P) - 1;    // codeword positions

  localparam int unsigned ATC_W    = $bits(atc_entry_t);
  localparam int unsigned BEAT_W   = DATA_WIDTH;
  localparam int unsigned PAD_ATC  = ECC_W - ATC_W;
  localparam int unsigned PAD_BEAT = ECC_W - BEAT_W;

  typedef struct packed {
    logic                err_double;
    logic                err_single;
    logic [ECC_BITS-1:0] parity;
    logic [ECC_W-1:0]    data;
  } ecc_result_t;

  // --------------------------------------------------------------------------
  // Encode: data -> {overall parity, Hamming check bits}
  // --------------------------------------------------------------------------
  function automatic logic [ECC_BITS-1:0] ecc_encode(input logic [ECC_W-1:0] d);
    logic [ECC_N-1:0]    cw;
    logic [ECC_BITS-1:0] p;
    logic                pb;
    int unsigned         di;
    cw = '0;
    p  = '0;
    di = 0;
    for (int pos = 1; pos <= ECC_N; pos++) begin
      if ((pos & (pos - 1)) != 0) begin
        if (di < ECC_W) cw[pos-1] = d[int'(di)];
        di = di + 1;
      end
    end
    for (int i = 0; i < ECC_P; i++) begin
      pb = 1'b0;
      for (int pos = 1; pos <= ECC_N; pos++) begin
        if ((pos & (1 << i)) != 0) pb = pb ^ cw[pos-1];
      end
      cw[(1 << i) - 1] = pb;
      p[i] = pb;
    end
    p[ECC_P] = ^cw;
    return p;
  endfunction

  // --------------------------------------------------------------------------
  // Decode: (data, parity) -> corrected data + fresh parity + error flags.
  // inj_single / inj_double corrupt the assembled codeword after storage, which
  // models a memory fault at the read port (test hook, one word per arm).
  // --------------------------------------------------------------------------
  function automatic ecc_result_t ecc_decode(
    input logic [ECC_W-1:0]    d,
    input logic [ECC_BITS-1:0] p,
    input logic                inj_single,
    input logic                inj_double
  );
    ecc_result_t      r;
    logic [ECC_N-1:0] cw;
    logic [ECC_P-1:0] syn;
    logic             overall;
    logic             sb;
    int unsigned      di;
    r   = '0;
    cw  = '0;
    syn = '0;
    di  = 0;
    for (int pos = 1; pos <= ECC_N; pos++) begin
      if ((pos & (pos - 1)) != 0) begin
        if (di < ECC_W) cw[pos-1] = d[int'(di)];
        di = di + 1;
      end
    end
    for (int i = 0; i < ECC_P; i++) cw[(1 << i) - 1] = p[i];

    if (inj_double) begin
      cw[0] = ~cw[0];
      cw[1] = ~cw[1];
    end else if (inj_single) begin
      cw[0] = ~cw[0];
    end

    for (int i = 0; i < ECC_P; i++) begin
      sb = 1'b0;
      for (int pos = 1; pos <= ECC_N; pos++) begin
        if ((pos & (1 << i)) != 0) sb = sb ^ cw[pos-1];
      end
      syn[i] = sb;
    end
    overall = (^cw) ^ p[ECC_P]; // overall parity check (extra bit is stored, not in cw)

    r.err_single = overall;
    r.err_double = (syn != '0) && !overall;

    if (r.err_single && (syn != '0)) begin
      if ((syn & (syn - 1)) == 0) begin
        // Syndrome points at a parity bit position: fix the stored parity.
        for (int i = 0; i < ECC_P; i++) begin
          if ((1 << i) == int'(syn)) cw[(1 << i) - 1] = ~cw[(1 << i) - 1];
        end
      end else begin
        // Syndrome points at a data bit position: fix the data bit.
        di = 0;
        for (int pos = 1; pos <= ECC_N; pos++) begin
          if ((pos & (pos - 1)) != 0) begin
            if ((pos == int'(syn)) && (di < ECC_W)) cw[pos-1] = ~cw[pos-1];
            di = di + 1;
          end
        end
      end
    end

    di = 0;
    for (int pos = 1; pos <= ECC_N; pos++) begin
      if ((pos & (pos - 1)) != 0) begin
        if (di < ECC_W) r.data[int'(di)] = cw[pos-1];
        di = di + 1;
      end
    end
    r.parity = ecc_encode(r.data);
    return r;
  endfunction

  // --------------------------------------------------------------------------
  // Width adapters (zero-pad to ECC_W so no call site casts widths).
  // --------------------------------------------------------------------------
  function automatic logic [ECC_BITS-1:0] atc_encode(input atc_entry_t d);
    return ecc_encode({{PAD_ATC{1'b0}}, d});
  endfunction

  function automatic atc_entry_t atc_decode(
    input  atc_entry_t         d,
    input  logic [ECC_BITS-1:0] p,
    input  logic               inj_single,
    input  logic               inj_double,
    output logic               err_single,
    output logic               err_double
  );
    ecc_result_t r;
    r = ecc_decode({{PAD_ATC{1'b0}}, d}, p, inj_single, inj_double);
    err_single = r.err_single;
    err_double = r.err_double;
    return atc_entry_t'(r.data[ATC_W-1:0]);
  endfunction

  function automatic logic [ECC_BITS-1:0] pri_encode(input pri_ctx_t d);
    return ecc_encode(d);
  endfunction

  function automatic pri_ctx_t pri_decode(
    input  pri_ctx_t           d,
    input  logic [ECC_BITS-1:0] p,
    input  logic               inj_single,
    input  logic               inj_double,
    output logic               err_single,
    output logic               err_double
  );
    ecc_result_t r;
    r = ecc_decode(d, p, inj_single, inj_double);
    err_single = r.err_single;
    err_double = r.err_double;
    return pri_ctx_t'(r.data);
  endfunction

  function automatic logic [ECC_BITS-1:0] beat_encode(input logic [BEAT_W-1:0] d);
    return ecc_encode({{PAD_BEAT{1'b0}}, d});
  endfunction

  function automatic logic [BEAT_W-1:0] beat_decode(
    input  logic [BEAT_W-1:0]   d,
    input  logic [ECC_BITS-1:0] p,
    input  logic               inj_single,
    input  logic               inj_double,
    output logic               err_single,
    output logic               err_double
  );
    ecc_result_t r;
    r = ecc_decode({{PAD_BEAT{1'b0}}, d}, p, inj_single, inj_double);
    err_single = r.err_single;
    err_double = r.err_double;
    return r.data[BEAT_W-1:0];
  endfunction

endpackage
