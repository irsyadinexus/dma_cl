# Milestone M8 — 1024-bit Device-Side Datapath & End-to-End Line Rate: Implementation Plan

## Context

M0–M7 are complete (HEAD `38a7af4`). M7 widened the link side to 1024 bits but left the device
slice at 64 B per AXI/stream beat, so end-to-end measured 13 GB/s while the link window reached
64 GB/s. The M8 design is in
`docs/superpowers/specs/2026-12-02-milestone-m8-wide-device-datapath-design.md`.

**Goal:** at 1024 bits, drain two reorder slots per commit/stream beat and move 128 B per AXI
beat in both directions, so an 8 KB ATC-hit H2C transfer sustains **≥ 90% of 31.5 GB/s
end-to-end** in simulation, without changing 512-bit behavior.

**Architecture:** `CPL_SLOTS` and `BEAT_BYTES` already exist in `dma_pkg`. The commit engine
reads a slot pair, decodes both with SECDED, concatenates `{slot1, slot0}`, and writes
`awsize = $clog2(BEAT_BYTES)` with `wstrb='1`. C2H fetches and writes `BEAT_BYTES` per beat by
deriving `arsize`/`arlen`/address stride from the same constant. Streams use full-width
`tkeep`. All expressions reduce to the M7 code when `BEAT_BYTES == 64`.

**Tech Stack:** SystemVerilog (IEEE 1800-2012), Verilator 5.054, GNU Make.

---

## Task 1: H2C dual-slot commit

**Files:** `rtl/blocks/dma_channel.sv`

- [ ] Replace the single-slot commit read with a pair: `commit_rd_off` in **slot units**
      (`(commit_beat_cnt+1)*CPL_SLOTS` during `C_W`/`C_ST`), `commit_rd_slot0`,
      `commit_rd_slot1`; decode both entries and expose `commit_rd_d0/d1`, `commit_rd_s0/s1`.
- [ ] Scrub each corrected slot in place; consume `commit_rd_d = d0 | d1`, `commit_rd_s = s0 | s1`.
- [ ] Assemble `commit_beat = {d1, d0}` (1024) / `d0` (512) for `mm_m2s.wdata` and `st_o.tdata`.
- [ ] Beat accounting: `commit_burst_len = ceil(expected/BEAT_BYTES)-1`, `awsize =
      $clog2(BEAT_BYTES)`, `wstrb='1`, stream `tlast`/`tkeep` per §3.2/§3.3.
- [ ] Verify: `make sim-m2 sim-m3 sim-m6` (512 build unchanged).

## Task 2: C2H 128-byte beats

**Files:** `rtl/blocks/dma_channel.sv`

- [ ] `C_AR`: `arsize = 3'(BEAT_SHIFT)`, `arlen = ceil(seg_len/BEAT_BYTES)-1`.
- [ ] `C_MWR`: `addr += BEAT_BYTES`, `wlast` when one beat remains, beat count derived from
      `seg_len/BEAT_BYTES`.
- [ ] `C_STFILL`: frame check on full `tkeep` (`'1`) and the final `tlast`; FIFO entries are
      `BEAT_BYTES` wide by construction.
- [ ] Keep AXI descriptor fetches single-slot.
- [ ] Verify: `make sim-m2 sim-m5 sim-m6`.

## Task 3: Update the M7 wide suite

**Files:** `sim/tb_m7.sv`

- [ ] Host write sink: consume `BEAT_BYTES` per MWr beat (was `TLP_BYTES`).
- [ ] TX-beat expectation: `512/BEAT_BYTES`.
- [ ] Verify: `make sim-m7` still passes (all other M7 checks unchanged).

## Task 4: M8 testbench

**Files:** `sim/tb_m8.sv` (copy of `tb_m7` plus M8 checks)

- [ ] Keep tests 1–5 (straddle, TX, BDP, hit-under-miss, link throughput).
- [ ] Test 6: 512 B H2C stream out → 4 beats of 128 B, full `tkeep`, one `tlast`, TUSER seed,
      AXI-MM idle.
- [ ] Test 7: 8 KB ATC-hit H2C → doorbell-to-IRQ ≥ 90% of 31.5 GB/s at 500 MHz, byte-exact.
- [ ] Verify: `make sim-m8` (needs `sim-m8` target: `+define+DMA_DATA_WIDTH=1024`).

## Task 5: Regression, README, commit

- [ ] `make clean && make lint && make lint-if && make lint-1024 && make sim-csr &&
      make sim-m2 && … && make sim-m7 && make sim-m8`.
- [ ] README: M8 row/checkbox/evidence, `tb_m8` in the tree, `sim-m8` in the commands and the
      full-regression line.
- [ ] Commit with the measured end-to-end/link numbers.
