# Design Specification: Milestone M7 — 1024-bit Straddle Datapath, BDP Buffer Sizing & SVM Latency Tuning
**Date**: 2026-12-02
**Status**: Draft for Review
**Target Milestone**: Milestone M7 (1024-bit PCIe app-interface datapath with straddled completion de-interleave, bandwidth-delay-product buffer sizing, and ATC hit-under-miss SVM latency tuning)

---

## 1. Executive Summary & Scope

This specification defines the micro-architecture for Milestone M7 of the IP-Agnostic PCIe Gen4
DMA core. M6 completed the AXI4-Stream device path, P2P window and SECDED protection. M7 closes
the line-rate gap identified in the architecture spec (§4, §8) by:

1. **Widening the PCIe app-interface datapath to 1024 bits** as a build-time option, with a
   **straddled completion de-interleave**: one 1024-bit RX beat carries two independent 512-bit
   TLP payload slots (`{slot1, slot0}`), each with its own completion metadata.
2. **Sizing the outstanding-read pipeline (BDP)** with a software-visible depth register and a
   read-credit gate, so the number of in-flight read beats can be matched to
   `BW × RTT` instead of the M3 fixed 16 tags/channel.
3. **Tuning SVM latency** by serving ATC hits while a translation miss is outstanding
   (hit-under-miss), instead of head-of-line blocking every channel behind one ATS round trip,
   plus counters that expose the residual stall to software.

Exit criterion (architecture spec §15): **sustains ≥90% of x16 line rate (31.5 GB/s) on an
ATC-hit read stream in simulation**, plus BDP stall measurement and hit-under-miss progress in
the presence of a delayed ATS response.

### 1.1 Non-Goals

- TX straddle **packing** stays in the PAA per `docs/m1_paa_contract.md` §4: the core supplies
  one TLP payload slot per write beat; the PAA packs headers/payloads into full beats.
- Device-side AXI4-MM / AXI4-Stream beats remain **one 512-bit TLP slot (64 B)** wide. The wide
  build widens the link-side datapath and the completion slot pair, not the device slice.
  This is deliberate: every device-side consumer (reorder RAM, commit engine, stream sink)
  works on 64 B TLP-slot granularity, keeping the commit engine and stream framing untouched.
- No change to ATS/PASID/PRI protocol semantics, P2P classification, or SECDED code.

### 1.2 Design Invariants

- **I1** `DATA_WIDTH = 512` remains the default build; every legacy testbench and the M2–M6
  feature set must pass unchanged (bit-identical behavior).
- **I2** At any width, `TLP_BYTES = 64` is the payload unit of one request/completion slot;
  the reorder RAM stores 512-bit slots and the commit engine drains 64 B per AXI beat.
- **I3** A completion beat's two slots belong to the same tag and channel; `meta1.tag` must
  equal `meta.tag`. The arbiter routes on `meta.tag[9:7]`; the TB checks the invariant.
- **I4** BDP credits count **outstanding read requests** (one MRd covers up to 512 B); a request
  retires when the last completion beat of its reply is accepted, whether that beat carried one
  or two slots.
- **I5** Hit-under-miss changes *scheduling*, never the *result*: every translated request is
  byte-identical with `SVM_CTRL.HUM_EN=1` or `0`.

---

## 2. Parameters

Added to `rtl/dma_pkg.sv`:

| Parameter | Value | Meaning |
|---|---|---|
| `` `DMA_DATA_WIDTH`` | 512 (default), 1024 (wide build) | PCIe app-interface beat width; set with `+define+DMA_DATA_WIDTH=1024` |
| `DATA_WIDTH` | `` `DMA_DATA_WIDTH`` | existing parameter, now macro-selected |
| `TLP_BYTES` | 64 | payload bytes per TLP slot / reorder entry |
| `TLP_SHIFT` | 6 | `$clog2(TLP_BYTES)` |
| `SLOT_W` | 512 | width of one TLP payload slot |
| `CPL_SLOTS` | `DATA_WIDTH / SLOT_W` (1 or 2) | completion slots per RX beat |
| `BEAT_BYTES` | `DATA_WIDTH / 8` | bytes per app-interface beat (64 or 128) |
| `SLOTS_PER_REQ` | `BEAT_BYTES / TLP_BYTES` (1 or 2) | request payload slots per beat |
| `TAGS_PER_CH` | **64** (was 16) | in-flight MRd tags per read channel |
| `REORDER_BEATS` | `TAGS_PER_CH × MAX_BURST_BEATS` = 512 | reorder entries per read channel (32 KB) |
| `BDP_DEFAULT` | `NUM_RD_CH × TAGS_PER_CH` = 256 | default outstanding-read-request depth |

`MAX_BURST_BEATS = 512 / TLP_BYTES = 8` is unchanged. `REORDER_BEATS` grows to 512, so the
reorder index and scoreboard slot offset widen to `SLOT_AW = $clog2(REORDER_BEATS) = 9` bits.

---

## 3. Wide Datapath & Straddled Completion De-interleave

### 3.1 Link-side layout

`pcie_cpl_bus_t` gains a second slot descriptor (the struct is packed, so field order defines the
wire layout):

```systemverilog
typedef struct packed {
  logic            valid;
  pcie_cpl_meta_t  meta;          // slot 0 metadata
  logic [DATA_WIDTH-1:0] rdata;   // [SLOT_W-1:0] = slot0 payload, [DATA_WIDTH-1:SLOT_W] = slot1 payload
  logic            slot1_valid;   // 1024-bit build: second TLP slot present
  pcie_cpl_meta_t  meta1;         // slot 1 metadata (same tag/channel as slot 0)
} pcie_cpl_bus_t;
```

- `CPL_SLOTS = 1` (512-bit build): `slot1_valid` is tied 0 by every producer; the channel ignores
  `rdata[1023:512]` (zero-width guard via a generate).
- `CPL_SLOTS = 2` (1024-bit build): a completion beat delivers **two 64 B TLP payloads**. The
  host/PAA de-straddles two TLPs into the low/high halves and supplies independent
  `byte_count`/`lower_addr`/`last` per slot.

### 3.2 Read request sizing

The H2C FSM issues one read request per beat with `len_bytes = BEAT_BYTES` (64 B at 512,
128 B at 1024) instead of the hard-coded 64 B. A wide request therefore retires in **one**
straddled completion beat carrying `CPL_SLOTS` slots.

### 3.3 Completion sink (H2C)

Per accepted completion beat:

- `nslots = 1 + (CPL_SLOTS == 2 && slot1_valid)`
- slot 0 is written to `reorder_ram[base]`, slot 1 to `reorder_ram[base + 1]`, where
  `base = scoreboard[tag].bytes_received >> TLP_SHIFT`; each entry is 512 bits and protected by
  its own SECDED parity word (`beat_encode`).
- `bytes_received += nslots × TLP_BYTES`; the tag becomes `TAG_COMMITTED` when
  `bytes_received >= expected_bytes` or either slot's `last` is set.
- Descriptor completions (`tag = {ch, 7'h7F}`) remain single-slot; slot 1 is ignored.

### 3.4 Commit engine

The commit engine is unchanged in granularity: it drains one 512-bit reorder entry per AXI beat
(64 B), so at 1024 bits the AXI write strobes cover only the low TLP slot:

```systemverilog
localparam logic [STRB_WIDTH-1:0] SLOT_KEEP =
    {STRB_WIDTH{1'b1}} >> (STRB_WIDTH - TLP_BYTES);  // '1 at 512; low 64 lanes at 1024
...
mm_m2s.awsize <= 3'(TLP_SHIFT);   // 6 = 64 B
mm_m2s.wstrb  <= SLOT_KEEP;
```

The AXI RAM model advances by `1 << awsize/arsize` (64 B), not by the bus width, so a wide bus
with half-filled beats addresses correctly. At 512 bits the two expressions are identical.

### 3.5 Streaming

`st_o.tkeep` / the C2H frame check use `SLOT_KEEP` (full keep at 512, low 64 B lanes at 1024),
because a stream beat still carries one TLP slot.

---

## 4. BDP Buffer Sizing

### 4.1 Registers

| Offset | Name | Fields |
|---|---|---|
| `0x9340` | `BDP_CTRL` | `[15:0]` depth in outstanding read requests (reset 256); `[16]` enable (reset 1) |
| `0x9344` | `BDP_STATUS` (RO) | `[15:0]` `bdp_stall_cycles` (saturating); `[31:16]` `outstanding_peak` |

### 4.2 Sizing rule

```
depth_min = ceil( (BW_bytes_per_s × RTT_s) / BEAT_BYTES )
```

For Gen4 x16 (~31.5 GB/s) and RTT = 1 µs: 31.5 KB in flight. A read request covers a full 512 B
segment, so the wide build needs **≥ 62 outstanding requests**; the default 256 leaves margin
for longer RTTs. At 512 bits the beat carries 64 B and a segment still takes eight completion
beats, so the same request depth holds twice the bytes — the wide build is the line-rate
configuration because the *link* retires 128 B per beat.

### 4.3 Mechanism

- `chan_arbiter` gains `input logic req_credit` (and `output logic credit_stall`). Read requests
  are grantable only when `req_credit` is high; write requests are unaffected.
- `dma_top` counts `outstanding_rd`:
  - `+1` on every granted read request (`host_req.valid && host_req_ready && is_read`);
  - `-1` when the **last** completion beat of a request is accepted
    (`host_cpl.meta.last || host_cpl.meta1.last`), clamped at 0;
  - cleared when any channel aborts (the pipeline is drained then, so a faulting request cannot
    stall the credit forever).
- `req_credit = !bdp_en || (outstanding + 1 <= depth)`.
- `bdp_stall_cycles` increments while `credit_stall` is high; `outstanding_peak` captures the
  maximum counter value since reset.

---

## 5. SVM Latency Tuning: ATC Hit-Under-Miss

### 5.1 Problem

The M4/M5 translation agent (`ats_pri_subsys.sv`) parks the whole requester path in `T_REQ`/
`T_WAIT` while one ATS request is outstanding. With SVM, an ATS round trip is hundreds of cycles;
a single miss therefore blocks *every* channel's translation, including ATC hits that need no
host traffic. That is the dominant SVM-induced latency term for mixed working sets.

### 5.2 Change

When `SVM_CTRL.HUM_EN = 1`, `T_REQ`/`T_WAIT` keep the hit path open:

- An incoming request that **hits** the ATC (valid, permitted, no double-bit ECC error) is
  translated and emitted in the same cycle the miss is outstanding; `up_req_ready` follows
  `dn_req_ready`.
- A P2P-bypass request is likewise emitted during a miss.
- A second **miss** while one is outstanding still back-pressures (`up_req_ready = 0`) — the miss
  skid buffer holds exactly one request — and the cycle is counted as an SVM stall.
- `SVM_CTRL.HUM_EN = 0` restores the M6 behavior (full head-of-line block).

The parked miss resumes in `T_EMIT` unchanged; PRI resume keeps priority over the hit path.

### 5.3 Registers

| Offset | Name | Fields |
|---|---|---|
| `0x9348` | `SVM_CTRL` | `[0]` `HUM_EN` (reset 1) |
| `0x934C` | `SVM_STATUS` (RO) | `[15:0]` `svm_stall_cycles` (cycles a request waited behind an outstanding miss); `[31:16]` `hum_served` (hits emitted while a miss was outstanding) |

Both counters saturate at `16'hFFFF`.

---

## 6. Verification Plan (`sim/tb_m7.sv`, wide build)

Built with `+define+DMA_DATA_WIDTH=1024`; the legacy 512 build keeps its own suites.

1. **Wide RX straddle integrity** — 512 B H2C read with 4 × 128 B requests. Expect 4 completion
   beats carrying 8 slots, byte-exact RAM contents, and one ATS translation (ATC hit after the
   first fill).
2. **Wide TX** — 512 B C2H write. Expect 8 × 64 B write beats with correct `wlast`, byte-exact
   host memory, and one ATS request per segment (no TX widening claim).
3. **BDP sizing** — host delays completions (emulated RTT). With `BDP_CTRL.depth = 4` the stall
   counter must be non-zero and the transfer must still complete; with depth 256 the stall
   counter must stay 0.
4. **SVM hit-under-miss** — channel 0 takes a page miss whose ATS response is held 200 cycles;
   channel 1 requests a prefilled ATC page and must complete while channel 0 is waiting
   (`hum_served > 0`). With `SVM_CTRL.HUM_EN = 0` channel 1 must not complete before the held
   response is released (`svm_stall_cycles > 0`).
5. **Sustained throughput** — 8 KB ATC-hit H2C stream. Two metrics are reported: the
   **link window** (first to last accepted completion beat) and end-to-end (doorbell to IRQ).
   The exit criterion applies to the link datapath: ≥ 90% of 31.5 GB/s at the 500 MHz nominal
   core clock. End-to-end is reported for transparency (it is bounded by the 64 B/cycle AXI
   commit drain, spec non-goal §1.1).

---

## 7. Risks & Mitigations

| Risk | Mitigation |
|---|---|
| Widening `DATA_WIDTH` changes many derived widths | Single macro switch; `lint`/M2–M6 regressions run at 512; `lint-1024` elaborates the wide build |
| `TAGS_PER_CH` 16→64 widens reorder/tag math | `SLOT_AW` derived from `REORDER_BEATS`; tag literal field restored to `{ch,1'b0,ptr}` |
| Slot pair with mismatched tags | Invariant I3; TB checks `meta1.tag == meta.tag`; arbiter routes on slot 0 |
| BDP credit leaks on aborted reads | Counter cleared on channel abort / disable; depth is a soft cap, not a correctness gate |
| Hit-under-miss ordering with PRI resume | PRI resume keeps highest mux priority; HUM only serves hits/bypass during `T_REQ`/`T_WAIT` |
| AXI protocol at 1024 bits (half-filled beats) | `awsize=64 B`, `wstrb = SLOT_KEEP`; RAM model strides by `1<<awsize` |
