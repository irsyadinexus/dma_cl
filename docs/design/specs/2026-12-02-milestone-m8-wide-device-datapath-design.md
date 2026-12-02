# Design Specification: Milestone M8 — 1024-bit Device-Side Datapath & End-to-End Line Rate
**Date**: 2026-12-02
**Status**: Draft for Review
**Target Milestone**: Milestone M8 (close the end-to-end throughput gap left by M7)

---

## 1. Executive Summary & Scope

M7 widened the **link** side to 1024 bits and measured a 64 GB/s completion window, but the
end-to-end transfer was bounded at ~13 GB/s: the commit engine still drained one 512-bit TLP
slot (64 B) per AXI beat, and C2H read one 64 B AXI beat and emitted one 64 B MWr beat per
cycle. The M7 spec called this out as a non-goal (§1.1).

M8 closes that gap in the **wide build only** by making the device-side slice 1024 bits too:

1. **H2C commit**: drains **two reorder slots per beat** — one 1024-bit AXI write beat
   (`awsize=128 B`, `wstrb='1`) and one 1024-bit stream beat. SECDED is checked on both slots.
2. **C2H mover**: fetches **128 B per AXI read beat** (`arsize=128 B`) and emits **128 B per
   MWr beat**, halving the beat count for a segment.
3. **AXI4-Stream**: a wide stream beat carries 128 B (`tkeep` full width on out, full-keep frame
   check on in).

Exit criterion: **end-to-end (doorbell → done IRQ) ≥ 90% of x16 line rate (31.5 GB/s)** for an
8 KB ATC-hit H2C transfer in simulation, with the link-window measurement still ≥ 90%.

### 1.1 Non-Goals

- The 512-bit build is unchanged in behavior and timing (M8 features are constants in
  `dma_channel` that reduce to the M7 expressions when `CPL_SLOTS == 1` / `BEAT_BYTES == 64`).
- Link-side TX TLP packing remains in the PAA (M7 §1.1); M8 packs *device* beats, not TLPs.
- No change to ATS/PRI, BDP credits, SVM hit-under-miss, P2P or the SECDED code itself.

### 1.2 Invariants

- **I1** At 512 bits every commit/AXI/stream beat still carries exactly one 64 B TLP slot.
- **I2** Reorder storage remains 512-bit slots; a wide commit beat concatenates
  `{slot1, slot0}` and the AXI address advances by `BEAT_BYTES`.
- **I3** SECDED: a double-bit error in either slot of the pair aborts the channel
  (`ERR_ECC_UNCORR`); a single-bit error scrubs that slot and increments the corrected counter.
- **I4** Descriptor fetches remain single-slot (64 B) reads; the host returns `slot1_valid=0`.
- **I5** Stream framing at 1024 bits: `tkeep='1` (128 lanes), `tlast` on the final 128 B beat;
  TUSER seed preserved.

---

## 2. Parameters (unchanged from M7)

| Parameter | 512 build | 1024 build |
|---|---|---|
| `DATA_WIDTH` | 512 | 1024 |
| `TLP_BYTES` | 64 | 64 |
| `SLOT_W` | 512 | 512 |
| `CPL_SLOTS` | 1 | 2 |
| `BEAT_BYTES` | 64 | 128 |
| `BEAT_SHIFT` | 6 | 7 |

`MAX_BURST_BEATS = 512/64 = 8` reorder slots per tag; a 512 B segment therefore spans
`8/CPL_SLOTS` commit beats (8 at 512, 4 at 1024).

---

## 3. H2C Commit Engine (dual-slot drain)

### 3.1 Reorder read pair

`commit_rd_off` becomes a **slot pair** offset:

```systemverilog
wire [SLOT_AW-1:0] commit_rd_off  = (c_state == C_W || c_state == C_ST)
                                  ? SLOT_AW'((commit_beat_cnt + 1) * CPL_SLOTS) : '0;
wire [SLOT_AW-1:0] commit_rd_slot0 = base + commit_rd_off;
wire [SLOT_AW-1:0] commit_rd_slot1 = commit_rd_slot0 + 1;   // used when CPL_SLOTS == 2
```

Both slots are decoded (SECDED) and scrubbed independently; the FSM consumes the OR of the
error flags. The output beat is `{slot1_data, slot0_data}` at 1024 bits, `slot0_data` at 512.

### 3.2 Beat accounting

- `commit_burst_len = ceil(expected_bytes / BEAT_BYTES) - 1`.
- `awlen` uses the same value; `awsize = $clog2(BEAT_BYTES)` (6 or 7); `wstrb = '1`.
- `wlast`/`st_o.tlast` fire on the final **beat**, i.e. `expected_bytes <= BEAT_BYTES` for a
  single-beat tag and `commit_beat_cnt == commit_burst_len` otherwise.
- AXI RAM already advances by `1 << awsize`, so the 128 B beats address correctly with no
  further change.

### 3.3 Stream out

`st_o.tdata = {slot1, slot0}`, `st_o.tkeep = '1`, `tlast` per §3.2, `tuser = {16'h0, seed}`.

---

## 4. C2H Mover (128 B beats)

### 4.1 AXI read

`arsize = $clog2(BEAT_BYTES)`, `arlen = ceil(seg_len / BEAT_BYTES) - 1`; the FIFO holds up to
`MAX_BURST_BEATS` beats of `BEAT_BYTES` (8 × 128 B ≥ 512 B segment).

### 4.2 MWr emit

Per beat: `wdata = fifo_data[rd_ptr]`, `addr += BEAT_BYTES`, `wlast` when one beat remains,
`len_bytes = seg_len` (segment total, unchanged semantics).

### 4.3 Stream in

The C2H frame check requires full `tkeep` on interior beats and the exact `tlast` on the final
beat; at 1024 bits "full" means all 128 lanes.

---

## 5. Verification Plan (`sim/tb_m8.sv`, wide build)

`tb_m8` = `tb_m7` regression tests plus M8 checks:

1. **Wide RX straddle** (M7 test 1) — 4 beats / 8 slots for 512 B, byte-exact.
2. **Wide TX packed beats** — 512 B C2H gives **4** 128 B MWr beats, `wlast` on the fourth,
   byte-exact host memory.
3. **BDP sizing** (M7 test 3) — stall at depth 4, none at 256, byte-exact.
4. **Hit-under-miss** (M7 test 4) — sibling progresses during a held ATS response; HUM off
   stalls it; counters move.
5. **Link window** (M7 test 5) — ≥ 90% of 31.5 GB/s.
6. **Wide stream out** — 512 B H2C in stream mode gives 4 beats of 128 B with full `tkeep`,
   one `tlast`, TUSER seed, and no AXI-MM activity.
7. **End-to-end throughput** — 8 KB ATC-hit H2C: doorbell → done IRQ ≥ 90% of 31.5 GB/s at
   500 MHz (2 ns/cycle), with byte-exact data.

The legacy 512 suites (M2–M6) and `tb_m7` must stay green; `tb_m7`'s TX-beat expectation is
updated to the build's `BEAT_BYTES` (8 at 512, 4 at 1024).

---

## 6. Risks & Mitigations

| Risk | Mitigation |
|---|---|
| Dual-slot commit changes 512 behavior | `CPL_SLOTS`/`BEAT_BYTES` constants reduce to the M7 path; M2–M7 regressions are the guard |
| ECC pair errors | Decode both slots, OR the flags, scrub each corrected slot; M6 ECC tests at 512 unchanged |
| AXI 1024-bit half/fully-filled beats | `awsize/wstrb` follow `BEAT_BYTES`; RAM strides by `1<<size` |
| End-to-end still short of 28.35 GB/s | Per-tag AW/BRESP bubbles are the remaining term; if needed, prefetch the next tag's AW during C_W (measured first, then tuned) |
| C2H FIFO depth | 512 B segment = 4 beats at 1024; FIFO holds 8 — no change |
