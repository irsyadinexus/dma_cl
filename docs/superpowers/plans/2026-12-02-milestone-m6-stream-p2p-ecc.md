# Milestone M6 AXI4-Stream, P2P & ECC Implementation Plan

> **For agentic workers:** use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement M6 — per-channel AXI4-Stream device mode, P2P peer-BAR window routing,
SECDED protection of the ATC / PRI contexts / H2C reorder RAM — and fix the arbiter
burst-lock head-of-line block that M5's isolation test could not reach. Verified by
`make sim-m6` (9 directed tests) plus the full M2–M5 regression.

**Architecture:** Stream mode taps the existing per-segment data paths in `dma_channel.sv`
(commit engine for H2C, segment FIFO for C2H) instead of the AXI-MM master. P2P is a window
comparator in `ats_pri_subsys.sv` that can bypass ATS and set the no-snoop attribute. SECDED
is one codec package (`ecc_secded_pkg.sv`) called at every SRAM read/write port;
double-bit errors abort the owning channel with `ERR_ECC_UNCORR`.

**Tech Stack:** SystemVerilog (IEEE 1800-2012), Verilator 5.054, GNU Make.

**Spec:** [`docs/superpowers/specs/2026-12-02-milestone-m6-stream-p2p-ecc-design.md`](../specs/2026-12-02-milestone-m6-stream-p2p-ecc-design.md)

## Global Constraints

- No changes to `pcie_req_bus_t`, `pcie_cpl_bus_t`, `ats_pri_up_t`, `ats_pri_dn_t`, or the
  descriptor ABI.
- MM-mode behavior must stay bit-identical: with `CHx_STREAM_CTRL[0]=0`, `P2P_EN=0`,
  `ECC_CHK_EN=1` and no injection, the M2–M5 suites must pass unchanged.
- Every module-local variable declared inside a procedural block needs `automatic`
  lifetime (Verilator 5.054, commit `e363c17`).
- Verification order: `make lint && make lint-if && make sim-csr && make sim-m2 &&
  make sim-m3 && make sim-m4 && make sim-m5 && make sim-m6`.

## Review Focus

1. **Lock release must not reorder a channel's own beats.** The parked beat leaves via the
   PRI resume path with `up_req_ready = 0`; the channel's next beat is accepted only
   afterwards, so the resumed burst stays ordered (test 1).
2. **Stream `last`/`keep` are enforced, not assumed.** A malformed frame must abort the
   channel, never silently truncate the transfer (test 5).
3. **ECC injection corrupts exactly one stored word** and self-clears, so tests are
   deterministic and never leak into later transfers.
4. **Double-bit error handling is per-block.** ATC invalidates the entry, PRI frees the
   context, reorder drops the beat — all abort the owning channel with `ERR_ECC_UNCORR`.
5. **P2P bypass never issues an ATS request** and leaves non-window traffic untouched.

---

### Task 1: Arbiter burst-lock release

**Files:** `rtl/blocks/chan_arbiter.sv`, `rtl/dma_top.sv`

**Interfaces produced:** `chan_arbiter` port `input logic [NUM_CH-1:0] ch_block`.

- [ ] Add the `ch_block` port; skip blocked channels in both `pick_wrr_grant` passes
      (`if (reqs[idx].valid && cr[idx] > 0 && !valid && !ch_block[idx])`, and the same guard
      in pass 2).
- [ ] In the locked-grant `always_comb`: when `ch_block[burst_ch]`, drive `gnt_valid = 0`
      and leave `gnt` at its WRR value (the lock no longer overrides).
- [ ] In the sequential block, clear the lock in the same cycle:
      `if (in_burst && ch_block[burst_ch]) in_burst <= 1'b0;` before the existing grant
      handling.
- [ ] `dma_top`: `.ch_block(ch_suspend)` on `u_arb` (`ch_suspend` is the M5 PRI suspend
      mask; declared at `rtl/dma_top.sv:168-171`).
- [ ] Verify: `make lint` and `make sim-m3` (out-of-order/reorder + WRR still pass).

### Task 2: Package additions

**Files:** `rtl/dma_pkg.sv`

- [ ] Add `ERR_ST_FRAME = 4'hC` to `err_code_e` (after `ERR_4KB_VIOL = 4'hB`).
- [ ] No other type changes; `pri_ctx_t`, `axis_data_t`, `dev_mode_e` are reused.
- [ ] Verify: `make lint`.

### Task 3: SECDED codec package

**Files:** new `rtl/blocks/ecc_secded_pkg.sv`

- [ ] `package ecc_secded_pkg` importing `dma_pkg`; `localparam ECC_W = $bits(pri_ctx_t)`
      (widest protected word), `ECC_BITS = $clog2(ECC_W) + 2`.
- [ ] `function automatic logic [ECC_BITS-1:0] ecc_encode(input logic [ECC_W-1:0] d)`:
      place data bits at non-power-of-two codeword positions, then Hamming check bits and one
      overall parity bit.
- [ ] `function automatic ecc_result_t ecc_decode(d, p, inj_single, inj_double)` returning
      `{err_double, err_single, parity, data}`: single-bit → corrected data + fresh parity +
      `err_single`; double-bit → `err_double`, data not to be consumed.
- [ ] Injection muxes: `inj_double` flips bits 0 and 1 of the assembled codeword after storage,
      `inj_single` flips bit 0 (`inj_double` wins).
- [ ] Zero-padding adapters `atc_encode/atc_decode`, `pri_encode/pri_decode`,
      `beat_encode/beat_decode` so call sites never cast widths.
- [ ] Verify: `make lint`.

### Task 4: CSR additions

**Files:** `rtl/blocks/csr_block.sv`, `rtl/dma_top.sv`

**Interfaces produced:** `p2p_ctrl_o[31:0]`, `p2p_base_o[63:0]`, `p2p_limit_o[63:0]`;
`p2p_stat_i[31:0]`, `ecc_ctrl_o[31:0]`, `ecc_stat_i[31:0]`.

- [ ] New offsets in the extension region: `E_P2P_BASE_LO=0x324`, `E_P2P_BASE_HI=0x328`,
      `E_P2P_LIMIT_LO=0x32C`, `E_P2P_LIMIT_HI=0x330`, `E_P2P_STATUS=0x334`,
      `E_ECC_CTRL=0x338`, `E_ECC_STATUS=0x33C` (no collision with the stream/PASID/ATS
      ranges, which end at `0x230` / `0x308`).
- [ ] Byte-strobed write paths via `apply_be`; `P2P_CTRL` keeps its existing storage and
      gains documented bits `[2:0]`.
- [ ] `E_ECC_STATUS` is W1C on bits `[1:0]` and RO elsewhere; `E_ECC_CTRL[1]`
      (`ECC_INJ_ARM`) is cleared by the engine when the injection fires (input drives the
      clear).
- [ ] Top wiring: `p2p_ctrl`, `p2p_base`, `p2p_limit`, `p2p_stat`, `ecc_ctrl`, `ecc_stat`.

### Task 5: H2C stream emit

**Files:** `rtl/blocks/dma_channel.sv`

- [ ] Replace `assign st_o = '0;` with a registered/comb output muxed by `ctrl.mode`.
- [ ] In the commit engine (`c_state`), branch on `ctrl.mode == DEV_AXI_ST`: skip
      `AW/W/B` entirely; drive `st_o.valid/data/keep/last/user` per §3.2; advance on
      `st_o_ready`; keep the existing tag/scoreboard/`bytes_xferred` bookkeeping.
- [ ] `st_o.last` = final beat of the transfer (last beat of the last segment), not of each
      512 B segment.
- [ ] With `ctrl.mode == DEV_AXI_MM`, keep the existing AXI-MM sequence unchanged.

### Task 6: C2H stream fill + channel fault side-band

**Files:** `rtl/blocks/dma_channel.sv`

- [ ] Add `C_STFILL` to `c_state_e`; for `ctrl.mode == DEV_AXI_ST` replace `C_AR`/`C_STG`
      with `C_STFILL`, filling `fifo_data[0..7]` from `st_i` (`st_i_ready` in that state
      only), then enter `C_MWR` exactly as the MM path does.
- [ ] Validate framing: `keep` all-ones except the transfer's final beat; `last` exactly on
      the final beat. On violation: drop `req.valid`, set `fault_req_o` with
      `fault_code_o = ERR_ST_FRAME`, drain the segment FIFO, return to `C_IDLE`.
- [ ] New outputs `fault_req_o` / `fault_code_o` (1-cycle pulse, `ERR_NONE` when idle).
- [ ] `dma_top`: OR the per-channel `fault_req_o` into `fault_abort[i]` and select
      `fault_code_o` when set (subsystem `fault_err` remains the fallback), so the existing
      sticky latch / 16-cycle stretch / IRQ logic is untouched.
- [ ] Reset `st_i_ready = 0` and `st_o = '0` in MM mode (both visible in the TB).

### Task 7: P2P window in the subsystem

**Files:** `rtl/blocks/ats_pri_subsys.sv`, `rtl/dma_top.sv`

**Interfaces produced:** `input logic [31:0] p2p_ctrl`, `input logic [63:0] p2p_base`,
`input logic [63:0] p2p_limit`, `output logic [31:0] p2p_stat`.

- [ ] `wire p2p_hit = p2p_ctrl[0] && (up_req.req.addr >= p2p_base) && (up_req.req.addr < p2p_limit);`
- [ ] In the `T_IDLE` datapath branch, when `p2p_hit && p2p_ctrl[1]`: `dn_req = up_req`,
      `dn_req.req.at = AT_UNTRANSLATED`, `dn_req.req.ns = p2p_ctrl[2]`,
      `up_req_ready = dn_req_ready && !ch_blocked`; no ATC lookup, no ATS request, no park.
- [ ] When `p2p_hit && !p2p_ctrl[1]`: normal path, but the emitted request carries
      `ns = p2p_ctrl[2]` (hit path and `T_EMIT` path).
- [ ] `p2p_stat = {15'b0, p2p_ctrl[0], hit_cnt[15:0]}`; `hit_cnt` increments on each
      accepted in-window request.
- [ ] Verify with test 6 (P2P bypass + NS).

### Task 8: ECC on ATC and PRI contexts

**Files:** `rtl/blocks/ats_pri_subsys.sv`

- [ ] Store `{parity, data}` alongside each structure: `atc_parity[ATC_ENTRIES]`,
      `pri_ctx_parity[PRI_CONTEXTS]`; call `pri_encode` on every write
      (ATC fill/scrub, context allocate/update) and decode on every read (lookup loop,
      context use).
- [ ] ATC lookup: single-bit → correct, rewrite corrected entry with fresh parity, count;
      double-bit → clear the entry's valid bit, `fault_ch` = requester, `fault_code =
      ERR_ECC_UNCORR`, go `T_FAULT` (no ATS request issued).
- [ ] PRI context read (allocation scan, `P_PAGE_REQ`, `P_XWAIT`, `P_RESUME`): single-bit →
      correct + scrub + count; double-bit → `pri_abort` with `ERR_ECC_UNCORR`, free the
      context.
- [ ] `ECC_CTRL`/`ECC_STATUS` plumbing: `ECC_CHK_EN` bypasses correction (decode passthrough),
      injection one-shot muxed into the selected block's encode, corrected counter and
      uncorrectable sticky exported to `dma_top`.

### Task 9: ECC on the H2C reorder RAM

**Files:** `rtl/blocks/dma_channel.sv`

- [ ] `reorder_parity[REORDER_BEATS]`; encode on completion write, decode on commit read.
- [ ] Single-bit → corrected beat committed, count event. Double-bit → abort the committing
      channel with `ERR_ECC_UNCORR` via the Task 6 fault side-band, drop the beat.
- [ ] Injection block select `REORDER` routes to this instance.

### Task 10: Directed suite `sim/tb_m6.sv`

**Files:** `sim/tb_m6.sv`

- [ ] Copy `sim/tb_m5.sv` (RC + IOMMU + PRI responder BFM), rename to `tb_m6`.
- [ ] Add a stream sink/source BFM: `st_o_ready` programmable (default 1), records accepted
      `st_o` beats (data/keep/last/user); `st_i` driver task `push_beat(data, keep, last,
      user)` with `st_i_ready` handshake.
- [ ] Add an ECC injection helper: `arm_ecc(block, double)` writing `ECC_CTRL`.
- [ ] Implement tests 1–9 of spec §8 verbatim (addresses chosen in the 0x0010_0000 …
      0x0100_1000 range, no overlap with tb_m5 mappings).
- [ ] Test 1 must assert the 512-byte C2H pattern byte-for-byte after resume, not just the
      IRQ.
- [ ] Watchdog `#2000000`, message prefix `[tb_m6]`.

### Task 11: Makefile, README, regression

**Files:** `Makefile`, `README.md`

- [ ] Add `sim-m6` cloned from `sim-m5` (`sim/tb_m6.sv`, `--top-module tb_m6`, `-o tb_m6`)
      and to `.PHONY`.
- [ ] Run `make clean && make lint && make lint-if && make sim-csr && make sim-m2 &&
      make sim-m3 && make sim-m4 && make sim-m5 && make sim-m6`; expect exit 0,
      `[tb_m6] ALL TESTS PASSED (0 errors)`, 0 warnings.
- [ ] README: M6 checkbox `[x]`, milestone row `Done` with spec/plan links and the decisions
      cell (stream mode tap, P2P window + ATS bypass, SECDED with ERR_ECC_UNCORR,
      arbiter burst-lock release), `### 6. Milestone M6 …` evidence block, `sim-m6` added to
      the run commands and the full-regression line, tree/sim list updated.
- [ ] Commit: `feat(m6): AXI4-Stream, P2P window & SECDED + arbiter lock release` (push is
      the user's call).
