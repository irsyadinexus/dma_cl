# Milestone M7 — 1024-bit Straddle Datapath, BDP Sizing & SVM Latency Tuning: Implementation Plan

## Context

README lists M7 as the last planned milestone ("1024-bit straddle datapath, Bandwidth-Delay
Product buffer sizing, and SVM end-to-end latency tuning"). M6 is complete and committed. The
M7 design is in `docs/superpowers/specs/2026-12-02-milestone-m7-wide-straddle-bdp-svm-design.md`.

**Goal:** implement the three M7 features end to end — a build-selectable 1024-bit PCIe
app-interface datapath with two-slot straddled completion de-interleave, a
software-sized outstanding-read (BDP) credit pipeline, and ATC hit-under-miss — verify them in a
new wide-build testbench, and keep the 512-bit legacy suites green.

**Architecture:** `DATA_WIDTH` is selected by `` `DMA_DATA_WIDTH`` (default 512; 1024 via
`+define`). At 1024 bits one RX completion beat carries two 512-bit TLP payload slots with
independent metadata; the H2C sink writes two reorder entries per beat. Read requests size to
`BEAT_BYTES`, so one request retires per straddled beat. The commit engine and device slice stay
64 B/slot (`awsize=64 B`, `wstrb=SLOT_KEEP`). BDP is an arbiter read-credit gate fed by a
top-level outstanding-beat counter; SVM hit-under-miss keeps the ATC hit path open during
`T_REQ`/`T_WAIT`.

**Tech Stack:** SystemVerilog (IEEE 1800-2012), Verilator 5.054, GNU Make.

---

## Task 1: Package parameters and completion slot descriptor

**Files:** `rtl/dma_pkg.sv`

- [ ] Select `DATA_WIDTH` from a macro defaulting to 512:
      `` `ifndef DMA_DATA_WIDTH `define DMA_DATA_WIDTH 512 `endif ``; then
      `localparam int unsigned DATA_WIDTH = `DMA_DATA_WIDTH;`.
- [ ] Add `TLP_BYTES = 64`, `TLP_SHIFT = 6`, `SLOT_W = 512`, `CPL_SLOTS = DATA_WIDTH/SLOT_W`,
      `BEAT_BYTES = DATA_WIDTH/8`, `SLOTS_PER_REQ = BEAT_BYTES/TLP_BYTES`.
- [ ] Raise `TAGS_PER_CH` 16 → 64; derive `SLOT_AW = $clog2(REORDER_BEATS)` (9) and
      `BDP_DEFAULT = NUM_RD_CH*TAGS_PER_CH` (256).
- [ ] Extend `pcie_cpl_bus_t` with `slot1_valid` and `meta1` (a second `pcie_cpl_meta_t`) after
      `rdata`; document that `rdata[1023:512]` is slot 1 at 1024 bits.
- [ ] Verify: `make lint` (512 build still elaborates; all producers tie `slot1_valid=0`).

## Task 2: Wide completion sink, slot strobes and tag width

**Files:** `rtl/blocks/dma_channel.sv`

- [ ] Widen `ram_slot_offset`, `commit_rd_off`, `commit_rd_slot`, `ram_wr_idx` to `SLOT_AW`
      (replace literal `7'` casts).
- [ ] Fix the data tag literal to `{CH_ID[2:0], 1'b0, alloc_tag_ptr}` (6-bit tag for 64 tags);
      keep descriptor tags `{CH_ID[2:0], 7'h7F}`.
- [ ] Read requests: `len_bytes <= 13'(BEAT_BYTES)`.
- [ ] Completion sink: split `cpl.rdata` into `cpl_slot0`/`cpl_slot1` (generate on `CPL_SLOTS`),
      write 1 or 2 reorder/parity entries per beat, advance `bytes_received` by
      `nslots × TLP_BYTES`, commit on either slot's `last`.
- [ ] Commit: `awsize = 3'(TLP_SHIFT)`, `wstrb = SLOT_KEEP`, AXI address stride `TLP_BYTES`;
      stream `tkeep` and the C2H frame check also use `SLOT_KEEP`.
- [ ] Verify: `make sim-m2 … sim-m6` unchanged at 512.

## Task 3: AXI RAM beat stride

**Files:** `sim/axi_ram.sv`

- [ ] Advance `w_addr`/`r_addr` by `1 << awsize` / `1 << arsize` instead of `STRB_WIDTH`, so
      half-filled 1024-bit beats address correctly (identical at 512).
- [ ] Verify: `make sim-m2 sim-m3`.

## Task 4: Arbiter read-credit gate

**Files:** `rtl/blocks/chan_arbiter.sv`

- [ ] Add `input logic req_credit`, `output logic credit_stall`.
- [ ] Extend `pick_wrr_grant` with a `credit_ok` input: read requests need credit, writes do not.
- [ ] `credit_stall = !req_credit && !gnt_valid && any channel has a valid read request that is
      not blocked`.
- [ ] Verify: `make lint`.

## Task 5: BDP accounting and registers

**Files:** `rtl/dma_top.sv`, `rtl/blocks/csr_block.sv`

- [ ] CSR: `BDP_CTRL` (0x9340), `BDP_STATUS` (0x9344), `SVM_CTRL` (0x9348), `SVM_STATUS`
      (0x934C) with resets `{depth=256, en=1}`, `hum_en=1`; saturating 16-bit counters.
- [ ] Top: `outstanding_rd_beats` counter (+1 per granted read request, −1 per accepted
      completion beat, clamp 0, cleared on channel abort/disable); `req_credit` from depth/en;
      `bdp_stall_cycles` and `outstanding_peak`; wire to the arbiter and CSR.
- [ ] Verify: `make sim-csr` still passes; `make lint`.

## Task 6: ATC hit-under-miss

**Files:** `rtl/blocks/ats_pri_subsys.sv`

- [ ] Add `input logic [31:0] svm_ctrl`, `output logic [31:0] svm_stat`.
- [ ] In `T_REQ`/`T_WAIT`: when `svm_ctrl[0]`, serve ATC hits (and P2P bypass) combinationally;
      keep `up_req_ready = 0` for misses.
- [ ] Counters: `hum_served` on HUМ-served handshakes; `svm_stall_cycles` per cycle a request
      waits behind the outstanding miss; saturate both.
- [ ] PRI resume keeps mux priority over the hit path.
- [ ] Verify: `make sim-m4 sim-m5` (no behavior change with a single outstanding miss).

## Task 7: Wide build lint and testbench

**Files:** `Makefile`, `sim/tb_m7.sv`

- [ ] `lint-1024` (elaborate with `+define+DMA_DATA_WIDTH=1024`) and `sim-m7`
      (`+define+DMA_DATA_WIDTH=1024`, run `tb_m7`).
- [ ] `tb_m7` (5 tests, spec §6): wide RX straddle integrity, wide TX, BDP sizing (depth 4 vs
      256 with a held completion), hit-under-miss (delayed ATS response, on/off comparison),
      sustained ATC-hit throughput ≥ 90% of 31.5 GB/s.
- [ ] Verify: `make lint-1024 && make sim-m7`.

## Task 8: Regression and README

- [ ] `make clean && make lint && make lint-if && make sim-csr && make sim-m2 && make sim-m3 &&
      make sim-m4 && make sim-m5 && make sim-m6 && make lint-1024 && make sim-m7`.
- [ ] README: M7 row/checkbox/evidence, tree entries (`straddle` counters, `tb_m7`), regression
      command.
