# Design Specification: Milestone M6 AXI4-Stream Extension, P2P Routing & ECC

**Date**: 2026-12-02
**Status**: Draft for Review
**Target Milestone**: M6 (AXI4-Stream device mode, peer-to-peer window routing,
SECDED protection of the on-chip SRAMs, plus the arbiter burst-lock release that M5 left
open)

---

## 1. Executive Summary & Scope

M6 is the last feature milestone at the frozen 512-bit datapath (architecture spec §15):
the device side becomes protocol-selectable (AXI4-MM or AXI4-Stream per channel), host
traffic can target a peer EP BAR window without IOMMU translation, and every on-chip SRAM
carries SECDED with a defined correction/abort policy.

M6 also closes a defect the M5 suite could not see: `chan_arbiter.sv` locks the grant to a
channel mid multi-beat MWr burst, so a channel parked by the M5 PRI engine
(`ch_req_ready = 0`) keeps the bus and head-of-line blocks every sibling. M5's isolation
test used H2C reads only (single-beat MRd, `wlast = 1`), which never enters the lock.

**Objectives**
1. **R1 — Arbiter burst-lock release (prerequisite):** blocked channels are neither
   granted nor able to hold the burst lock; a parked C2H burst resumes after the PRI
   resume emission, in order.
2. **R2 — AXI4-Stream device mode:** `CHx_STREAM_CTRL[0] = 1` turns a channel's device side
   into stream pushes (H2C) or pulls (C2H); AXI-MM may master ports stay idle in that mode;
   framing (`TKEEP`/`TLAST`/`TUSER`) is defined and enforced; frames violating the contract
   abort with `ERR_ST_FRAME` (`4'hC`).
3. **R3 — P2P routing:** a 64-bit peer-BAR window selects host requests that bypass ATS and
   carry the no-snoop attribute; hits are counted for software.
4. **R4 — SECDED:** ATC entries, PRI fault contexts and the H2C reorder RAM are protected;
   single-bit errors are corrected in place and counted, double-bit errors abort the owning
   channel with `ERR_ECC_UNCORR` (`4'h7`).

**Non-goals:** no change to `pcie_req_bus_t`/`pcie_cpl_bus_t`/`ats_pri_up_t`/`ats_pri_dn_t`,
no change to the descriptor ABI, no 1024-bit work (M7), no driver code (the driver addendum
is written from this spec, not in this repo).

**Exit criterion:** `make sim-m6` — 9 directed tests green; `make lint`, `make lint-if`,
`make sim-csr`, `make sim-m2` … `make sim-m5` still green with 0 warnings.

## 2. R1 — Arbiter Burst-Lock Release

Current behavior (`rtl/blocks/chan_arbiter.sv`): `in_burst` is set when an accepted
non-`wlast` beat is a write, and while set `gnt`/`burst_ch` are forced to the locked
channel regardless of `m_req_ready`. A PRI-parked channel presents its next beat with
`valid = 1` and receives `ready = 0` (M5 per-channel gating), so the lock is never released
and no sibling channel can be granted.

Fix:
- New port `input logic [NUM_CH-1:0] ch_block` (driven from `dma_top`'s `ch_suspend`).
- `pick_wrr_grant` skips `ch_block[idx]` in both passes (never grant a blocked channel, even
  to refresh credits).
- Locked-grant mux becomes:
  `if (in_burst) begin if (ch_block[burst_ch]) begin gnt_valid = 1'b0; need_refresh = 1'b0; end else begin gnt = burst_ch; gnt_valid = ch_req[burst_ch].valid; end end`
- The sequential block clears the lock in the blocked cycle:
  `if (in_burst && ch_block[burst_ch]) in_burst <= 1'b0;`

Ordering argument: the parked beat is emitted by the PRI engine on `dn_req` directly, and
`up_req_ready` is 0 during that emission (M5 `pri_resume_drive`), so the channel's next beat
is accepted only after the parked beat left the subsystem. Interleaving of *other* channels'
beats between the parked beat and its successors is legal PCIe (distinct MWr TLPs, distinct
addresses); the channel's own per-segment beat order is preserved by the channel FIFO and is
re-established as a fresh burst by `in_burst` on the first accepted `!wlast` beat.

## 3. R2 — AXI4-Stream Device Mode

### 3.1 Mode selection

- `ctrl.mode` is `DEV_AXI_ST` when `CHx_STREAM_CTRL[0] = 1` (`csr_block` already drives
  `ch_ctrl.mode` from `stream_ctrl_r[g][0]`).
- Mode is sampled when the doorbell starts a transfer; changing it mid-transfer is
  undefined. Leftover `STREAM_CTRL[31:16]` is the `TUSER` seed (already `ctrl.stream_user`).
- In ST mode the channel's AXI-MM master port stays fully idle (`'0`), and in MM mode the
  stream ports stay idle (`st_o = '0`, `st_i_ready = 1'b0`). Both are visible in the TB.

```
H2C (IS_WRITE=0) ST:  host MRd -> completion -> reorder RAM -> commit engine -> st_o
H2C (IS_WRITE=0) MM:  host MRd -> completion -> reorder RAM -> commit engine -> AXI-MM AW/W/B
C2H (IS_WRITE=1) ST:  st_i -> 8-beat segment FIFO -> MWr beats -> requester
C2H (IS_WRITE=1) MM:  AXI-MM AR/R burst -> 8-beat segment FIFO -> MWr beats -> requester
```

The tap is at the existing segment FIFO boundaries, so tags, 4 KB segmentation, PASID and
ATS/PRI paths are untouched.

### 3.2 H2C stream emit

The in-order commit engine (`c_state`) replaces its AXI-MM AW/W/B sequence with a stream
push per beat, driving `st_o` from `reorder_ram[...]`:

| Field | Value |
|---|---|
| `valid` | reorder beat available for the current tag |
| `data` | `reorder_ram[slot]` |
| `keep` | `'1` for every beat except the transfer's final beat, which carries `'1` (transfers are 64-byte multiples at this width) |
| `last` | 1 on the final beat of the **transfer** (`rem beat index == burst_len` and the segment is the last of the transfer) |
| `user` | `{16'h0, ctrl.stream_user}` |

`st_o_ready = 0` stalls the commit engine with no data loss; `stat.bytes_xferred`
increments per accepted `st_o` beat. AXI-MM `awvalid/wvalid/bready` stay 0 in this mode.

### 3.3 C2H stream fill

For `ctrl.mode == DEV_AXI_ST`, the read-side states `C_AR`/`C_STG` are replaced by a stream
fill state `C_STFILL` that fills the same 8-beat FIFO from `st_i`:

```mermaid
stateDiagram-v2
    [*] --> C_IDLE
    C_IDLE --> C_STFILL : doorbell, segment start
    C_STFILL --> C_MWR : segment beats captured
    C_MWR --> C_NEXT : last MWr beat accepted
    C_NEXT --> C_STFILL : more segments
    C_NEXT --> C_IDLE : transfer done
```

| Rule | Behavior |
|---|---|
| `st_i_ready` | asserted only in `C_STFILL` while the segment FIFO has room |
| beat count | `burst_len + 1` beats per ≤512 B segment |
| `keep` | must be `'1` on every beat except the transfer's final beat, where any subset is allowed |
| `last` | must be 1 exactly on the transfer's final beat and 0 elsewhere |
| violation | abort the channel: `req.valid` dropped, `ERR_ST_FRAME` (`4'hC`) reported through the top-level abort path |

Data ordering into MWr beats is FIFO order, identical to the MM path. `TUSER` is ignored on
C2H. `stat.bytes_xferred` counts bytes actually accepted into MWr beats.

### 3.4 Stream error reporting

`ERR_ST_FRAME = 4'hC` is added to `err_code_e`. The channel cannot raise the top-level abort
itself today (`stat.err` is always `ERR_NONE`; aborts come from `ats_pri_subsys`), so M6 adds
a per-channel side-band: `output logic fault_req_o` + `output err_code_e fault_code_o` from
`dma_channel`, combined in `dma_top` with the subsystem's `fault_abort`/`fault_err` (OR for
the strobe, priority to the channel's own code) so the existing sticky/pulse-stretch/IRQ
logic is reused unchanged.

## 4. R3 — P2P Routing

A single 64-bit window `[p2p_base, p2p_limit)` (inclusive base, exclusive limit,
4 KB-granular) classifies host requests as peer traffic. Classification is on the request
address presented to the subsystem (untranslated VA, or PA for bypassed traffic).

| `P2P_CTRL` bit | Name | Behavior |
|---|---|---|
| `[0]` | `P2P_EN` | window comparison enabled |
| `[1]` | `P2P_BYPASS_ATS` | in-window requests bypass ATC/ATS entirely (peer BARs are physical): `dn_req = up_req`, `at = AT_UNTRANSLATED` |
| `[2]` | `P2P_NS` | in-window requests set `req.ns = 1` (no-snoop); MM path leaves `ns` from `ctrl.ns` |

- With `P2P_EN = 0` the datapath is bit-for-bit M5 behavior.
- With `P2P_EN = 1` and `P2P_BYPASS_ATS = 0`, in-window requests behave normally (ATS/NP) but
  carry `ns = P2P_NS`.
- `P2P_STATUS[15:0]` counts accepted in-window requests; `[16]` mirrors `P2P_EN`.
- The comparison lives in `ats_pri_subsys.sv` (single place where `at` and ATS decisions
  exist). P2P never parks a PRI context: bypass implies no translation request.
- No new error code: a misconfigured window simply produces normal (in-window) behavior.

## 5. R4 — SECDED

### 5.1 Protected SRAMs

| Block | Word width `W` | Check bits `ECC_BITS` | Policy |
|---|---|---|---|
| ATC (`atc_mem[ATC_ENTRIES]`) | `$bits(atc_entry_t)` (129) | `$clog2(W)+2` (10) | single: correct + scrub + count; double: invalidate entry, abort requester with `ERR_ECC_UNCORR` |
| PRI context (`pri_ctx[PRI_CONTEXTS]`) | `$bits(pri_ctx_t)` | `$clog2(W)+2` | single: correct + scrub + count; double: abort owner with `ERR_ECC_UNCORR`, free context |
| H2C reorder RAM (`reorder_ram[REORDER_BEATS]`) | `DATA_WIDTH` (512) | `$clog2(W)+2` (11) | single: correct + scrub + count; double: abort the committing channel with `ERR_ECC_UNCORR`, drop the beat |

Descriptor prefetch has no SRAM in this RTL (LL elements are consumed directly), so it is
out of scope; the architecture NFR-3 note is satisfied for every SRAM that exists.

### 5.2 Implementation

New codec package `rtl/blocks/ecc_secded_pkg.sv` — functions rather than a module, so one
codec width (the widest protected word) covers every protected SRAM; narrower words are
zero-padded by thin adapters and no call site hard-codes widths:

```systemverilog
package ecc_secded_pkg;
  localparam int unsigned ECC_W    = $bits(pri_ctx_t);   // widest protected word
  localparam int unsigned ECC_BITS = $clog2(ECC_W) + 2;  // Hamming + overall parity
  typedef struct packed {
    logic                err_double;
    logic                err_single;
    logic [ECC_BITS-1:0] parity;   // fresh check bits for the scrubbed word
    logic [ECC_W-1:0]    data;     // corrected data
  } ecc_result_t;
  function automatic logic [ECC_BITS-1:0] ecc_encode(input logic [ECC_W-1:0] d);
  function automatic ecc_result_t ecc_decode(input logic [ECC_W-1:0] d,
                                             input logic [ECC_BITS-1:0] p,
                                             input logic inj_single,
                                             input logic inj_double);
  // Zero-padding adapters: atc_encode/atc_decode, pri_encode/pri_decode,
  // beat_encode/beat_decode.
endpackage
```

- `ECC_BITS` = `$clog2(ECC_W) + 2`: `$clog2(ECC_W)+1` Hamming bits plus one overall
  parity bit, derived from `ECC_W` so the codec never hard-codes a structure width.
- Storage becomes `{parity, data}` in the existing arrays. Encode on write, decode on read.
- Injection muxes inside the decoder flip bit 0 (`inj_single`) or bits 0 and 1 (`inj_double`)
  of the assembled codeword after storage; the encode path is untouched, so an armed injection
  corrupts exactly one stored word, and a single-bit error yields the scrubbed data plus fresh
  `parity` for the write-back scrub.
- Error/status events are aggregated per block and reported to the CSR block; correction
  counts are free-running 16-bit counters summed in `ECC_STATUS[31:16]`.

### 5.3 CSR controls

| Offset | Register | R/W | Fields |
|---|---|---|---|
| `0x9338` | `ECC_CTRL` | R/W | `[0]` `ECC_CHK_EN` (1 = check/correct, 0 = pass through), `[1]` `ECC_INJ_ARM` (one-shot, self-clearing), `[2]` `ECC_INJ_DOUBLE`, `[4:3]` `ECC_INJ_BLOCK` (0=ATC, 1=PRI, 2=REORDER) |
| `0x933C` | `ECC_STATUS` | RO + W1C | `[0]` `UNCORR_STICKY`, `[1]` `CORR_STICKY`, `[15:2]` reserved, `[31:16]` corrected-event count |

Test flow for injection: write `ECC_CTRL` (arm + block + single/double), then cause the next
write to that SRAM (ATC refill after invalidation, PRI park, or reorder completion). The arm
clears when the injection fires.

## 6. CSR Map Additions

| Offset | Register | R/W | Fields |
|---|---|---|---|
| `0x9320` | `P2P_CTRL` (exists) | R/W | `[0]` `P2P_EN`, `[1]` `P2P_BYPASS_ATS`, `[2]` `P2P_NS` |
| `0x9324` | `P2P_BASE_LO` | R/W | base `[31:0]` |
| `0x9328` | `P2P_BASE_HI` | R/W | base `[63:32]` |
| `0x932C` | `P2P_LIMIT_LO` | R/W | limit `[31:0]` |
| `0x9330` | `P2P_LIMIT_HI` | R/W | limit `[63:32]` |
| `0x9334` | `P2P_STATUS` | RO | `[15:0]` window hits, `[16]` `P2P_EN` |
| `0x9338` | `ECC_CTRL` | R/W | see §5.3 |
| `0x933C` | `ECC_STATUS` | RO/W1C | see §5.3 |

`CHx_STREAM_CTRL` semantics are unchanged (bit 0 mode, `[31:16]` TUSER seed). `CAPABILITIES`
already advertises `AXIS_EN`, `P2P_EN`, `ECC_EN`; no change.

## 7. Module-Level Changes

| Module | Change |
|---|---|
| `rtl/dma_pkg.sv` | `ERR_ST_FRAME = 4'hC`; no bundle changes |
| `rtl/blocks/ecc_secded_pkg.sv` | new codec package per §5.2 |
| `rtl/blocks/dma_channel.sv` | `st_o`/`st_i` datapath per §3; per-channel `fault_req_o`/`fault_code_o`; AXI-MM ports idle in ST mode |
| `rtl/blocks/chan_arbiter.sv` | `ch_block` input, blocked-aware `pick_wrr_grant`, lock release |
| `rtl/blocks/ats_pri_subsys.sv` | P2P window compare/bypass/NS; ECC on ATC + PRI contexts; ECC abort codes |
| `rtl/blocks/csr_block.sv` | P2P window/status, ECC control/status registers |
| `rtl/dma_top.sv` | wire `ch_suspend` → arbiter `ch_block`; channel fault side-band OR into sticky/abort; P2P/ECC CSR signals |

## 8. Directed Verification Matrix (`sim/tb_m6.sv`)

BFM: tb_m5 (RC + IOMMU + PRI responder) plus a stream source/sink per channel and an ECC
injection driver. MM transfers keep using `axi_ram.sv`; ST tests drive/observe
`dev_st_o`/`dev_st_i`.

| # | Test | Stimulus | Expected |
|---|---|---|---|
| 1 | C2H parked mid-burst isolation | ch4 (write ch0) 512 B to a non-present page, PASID enabled; ch5 (write ch1) 512 B to a mapped page | ch5 done IRQ while ch4 still `ST_SUSPEND`; after page-in + PRG, ch4 completes with all 512 bytes in order and correct pattern |
| 2 | ST out framing | H2C 64 B, `STREAM_CTRL[0]=1`, `TUSER` seed `0xBEEF` | one `st_o` beat: `data` = host bytes, `keep='1`, `last=1`, `user[15:0]=0xBEEF`; AW/W/B idle |
| 3 | ST out backpressure | same as 2 with `st_o_ready` low for 20 cycles | no beat lost; `last` still exactly one; `bytes_xferred` reaches 64 |
| 4 | ST in | C2H 64 B via `st_i`, mapped page | host memory equals the pushed bytes; MWr beats carry `at=10b`, `len_bytes=64` |
| 5 | ST in framing violation | C2H, `st_i.keep != '1` on a non-last beat | abort IRQ, `CH_STATUS.err == ERR_ST_FRAME`, no done IRQ |
| 6 | P2P bypass + NS | window `[0x0100_0000, 0x0100_1000)`, `P2P_EN|P2P_BYPASS_ATS|P2P_NS`, write into window | host sees MWr with `at=00`, `ns=1`; ATS request count unchanged; `P2P_STATUS[15:0] == 1`, `[16] == 1` |
| 7 | ECC single-bit ATC | arm ATC single injection, invalidate ATC, H2C 128 B (two segments, same page) | transfer completes, `ECC_STATUS[31:16] >= 1`, `[1] == 1`, no channel error |
| 8 | ECC double-bit PRI context | arm PRI double injection, H2C to non-present page | abort IRQ, `CH_STATUS.err == ERR_ECC_UNCORR`, `ECC_STATUS[0] == 1`, context freed |
| 9 | ECC double-bit reorder | arm REORDER double injection, H2C 64 B | abort IRQ, `CH_STATUS.err == ERR_ECC_UNCORR`, `ECC_STATUS[0] == 1` |

## 9. Definition of Done & Quality Gates

1. `make lint && make lint-if` — 0 errors, 0 warnings.
2. Full regression `make sim-csr && make sim-m2 && make sim-m3 && make sim-m4 && make sim-m5` passes.
3. `make sim-m6` → `[tb_m6] ALL TESTS PASSED (0 errors)` (9 tests).
4. README: M6 checked, table row `Done` with this spec/plan, `sim-m6` evidence block,
   `make sim-m6` added to the run commands and the full-regression line.

## 10. Notes, Assumptions & ⚑RECONCILE

- `TUSER` is a 16-bit software seed in the low half on every beat; a real accelerator
  descriptor may want per-descriptor sideband — extend later without breaking framing.
- Reorder RAM is `REORDER_BEATS = 128` beats (8 KB) per channel in this RTL, below the
  architecture spec's 64 KB target; M7 sizing work owns that, M6 only protects what exists.
- A stream sink that never asserts `st_o_ready` stalls indefinitely (no ST timeout is
  defined); the channel can be terminated by `CH_EN=0`, which resets its FSM.
- ECC check-bit counts are structural (`$clog2(W)+1`), not databook-locked; if the target
  SRAM compiler mandates a fixed code, adjust `ecc_secded_pkg` only.
- P2P window decoding is address-only; switch/root-complex routing, ACS and ATS-for-P2P
  policy are host-platform concerns and stay out of the engine.
