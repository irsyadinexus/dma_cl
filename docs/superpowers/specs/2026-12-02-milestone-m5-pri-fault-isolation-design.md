# Design Specification: Milestone M5 PRI Page-Fault Suspend/Resume & Channel Isolation

**Date**: 2026-12-02
**Status**: Draft for Review
**Target Milestone**: M5 (PRI fault suspend/resume FSM, per-channel fault isolation,
`ST_SUSPEND` reporting, `PRI_CTRL`/`PRI_STATUS` CSR plumbing)

---

## 1. Executive Summary & Scope

M5 completes the SVM datapath defined in `docs/m1_ats_pri_microspec.md` §4 and the
architecture spec §8: pages the host IOMMU reports as `non_present` no longer abort with
`ERR_ATS_FAIL` — they are parked in a PRI fault-context table, a Page Request is issued,
and the owning *transfer* is suspended at a clean boundary. On PRG Response success the
engine retries the ATS translation, refills the ATC, re-emits the parked request, and frees
the context; on PRG failure or timeout the channel aborts with `ERR_PRI_FAIL` (`4'h9`) /
`ERR_PRI_TIMEOUT` (`4'hA`). While a channel is parked, its PCIe requests are not accepted
(`req_ready = 0`), so sibling channels proceed unblocked (spec NFR-1).

Core objectives:
1. **PRI Fault Context Table** (`PRI_CONTEXTS = 64`): each parked request stores the full
   untranslated `pcie_req_bus_t` plus `{channel, prg_idx, timeout counter}`.
2. **PRI Fault Engine FSM**: `P_IDLE → P_PAGE_REQ → P_WAIT_PRG → P_RETRY → P_RESUME`,
   one page request in flight at a time (DWC carries the messages; the FSM is ours).
3. **Per-channel suspend gating**: a suspended channel's requests are never accepted; the
   translation agent keeps serving all other channels, including ATS misses.
4. **Resume semantics**: PRG success ⇒ retry ATS once ⇒ ATC fill ⇒ emit parked request with
   `AT=10b` ⇒ free context. A retry that again reports `fail`/`non_present` aborts with
   `ERR_PRI_FAIL` (no PRI re-fault loop). Permission failure on retry aborts with
   `ERR_ATS_FAIL`.
5. **Timeout**: `PRI_CTRL.TIMEOUT_EN` arms a per-context `TIMEOUT_CYCLES` watchdog while
   waiting for the PRG response.
6. **Fallback**: `PRI_CTRL.bit0 = 0` ⇒ M4 behavior (`non_present` → `ERR_ATS_FAIL`).
7. **Status/observation**: `E_PRI_STATUS` reports active contexts / last PRG code / total
   page requests; parked channels report `ST_SUSPEND` via `CH_STATUS.state`.

## 2. Top-Level Datapath Changes

```
csr_block ──pri_ctrl──► ats_pri_subsys
    ▲    ◄─pri_status──   ├── ATC / Translation Agent (M4, unchanged behavior)
    │                     ├── PRI Fault Engine (M5): ctx table + FSM
    │                     └── ch_suspend_o[NUM_CH] ──► dma_top → ch_stat[i].state = ST_SUSPEND
    │  pri_en = PRI_CTRL[0]
arb_req ──► [per-channel gating] ──► agent/PRI ──► host_req
host_cpl ──► straight to channels (tag demux, unchanged)
```

No changes to `dma_channel.sv`, `chan_arbiter.sv`, or the message bundles.

## 3. PRI Fault Context Table

One entry per parked request, allocated on `ats_rsp.non_present` when `pri_en = 1`:

```systemverilog
typedef struct packed {
  logic          valid;
  logic [2:0]    ch;        // from req.tag[9:7]
  logic [8:0]    prg_idx;   // == context index
  logic [15:0]   timeout_cnt;
  pcie_req_bus_t req;       // parked untranslated request (skid copy)
} pri_ctx_t;
```

- Allocation: first-free scan (same pattern as the ATC `alloc_slot`). Table full ⇒ abort
  with `ERR_PRI_FAIL`.
- `prg_idx` equals the context index, so `pri_rsp_prg_idx` matching is an index compare.
- `ch_suspend_o[c] = |any valid context with ch == c|`.

## 4. PRI Fault Engine FSM

```mermaid
stateDiagram-v2
    [*] --> P_IDLE
    P_IDLE --> P_PAGE_REQ : oldest valid context
    P_PAGE_REQ --> P_WAIT_PRG : pri_req_valid & pri_req_ready
    P_WAIT_PRG --> P_RETRY : pri_rsp code == SUCCESS
    P_WAIT_PRG --> P_IDLE : code != SUCCESS → abort ERR_PRI_FAIL
    P_WAIT_PRG --> P_IDLE : timeout → abort ERR_PRI_TIMEOUT
    P_RETRY --> P_XWAIT : ATS req issued (agent idle)
    P_XWAIT --> P_RESUME : rsp ok → ATC fill, AT=10b
    P_XWAIT --> P_IDLE : fail/non_present → abort ERR_PRI_FAIL
    P_XWAIT --> P_IDLE : perm fail → abort ERR_ATS_FAIL
    P_RESUME --> P_IDLE : parked req emitted, ctx freed
```

- **P_PAGE_REQ**: `pri_req_addr = {vpn, 12'b0}`, PASID fields and `rd`/`wr` copied from the
  parked request, `pri_req_prg_idx = ctx index`.
- **P_WAIT_PRG**: `timeout_cnt` counts `core_clk` cycles when `PRI_CTRL.TIMEOUT_EN`;
  on expiry abort with `ERR_PRI_TIMEOUT`.
- **P_RETRY / P_XWAIT**: shares the ATS request path with the translation agent. A single
  shared 8-bit ATS request-id counter (`ats_id_ctr`) is introduced; the agent latches its id
  when it issues `T_REQ`, the PRI engine latches its id when it issues `P_RETRY`, and each
  engine matches its own id against `ats_dn.ats_rsp_id`. The agent has priority on `ats_up`
  and on `dn_req`; the PRI engine only issues its retry / emission when the agent is idle
  (`state == T_IDLE && !up_req.valid` for retry; `state != T_EMIT` and no hit-emit for
  resume).
- **P_RESUME**: emits the parked request with the substituted physical address and
  `AT = AT_TRANSLATED`; on `dn_req` acceptance the context is freed and `ch_suspend_o`
  deasserts, releasing the channel.
- **Abort** = 1-cycle pulse on `fault_abort_o[ch]` with the selected `err_code_e`
  (`ERR_PRI_FAIL`, `ERR_PRI_TIMEOUT`, or `ERR_ATS_FAIL`), context freed, channel released.
  `dma_top`'s existing 16-cycle `abort_pulse_cnt` stretch and `ch_err_sticky` latch the
  error for CSR readout.

## 5. Channel Isolation (NFR-1)

- **Suspension boundary**: the faulted request was accepted into the agent skid
  (`up_req_ready = 1`), so the channel considers it in flight. The parked channel gets
  `up_req_ready = 0` for every later request (per-channel gating on `req.tag[9:7]`), so its
  H2C scoreboard holds at most the faulted tag and its C2H MWr burst stalls mid-burst with
  the first beat parked.
- **Ordering/fence**: whole-channel suspension means no later request from that channel is
  ever accepted while parked; the per-page fence requirement of the micro-spec (§6) is
  satisfied by construction.
- **Shared resources**: the parked channel keeps its own tags/scoreboard (the completion
  arrives after resume through the unchanged tag demux); no shared tag/credit state is
  held by the PRI engine.
- **Agent independence**: ATS misses and hits of other channels proceed while the PRI
  engine waits for a PRG response — the PRI wait never raises `up_req_ready = 0` globally
  (unlike the M4 single-skid `T_WAIT`, which is unchanged for ATS).

## 6. CSR Block Extensions (`csr_block.sv`)

| Offset | Register | R/W | Fields |
|---|---|---|---|
| `0x9310` | `E_PRI_CTRL` | R/W (exists) | `[0]` `PRI_EN`, `[1]` `TIMEOUT_EN`, `[15:8]` `TIMEOUT_CYCLES` (core_clk cycles, ⚑RECONCILE) |
| `0x9314` | `E_PRI_STATUS` | RO (new source) | `[7:0]` active fault contexts, `[15:8]` last `pri_rsp_code`, `[31:16]` total page requests issued |

New ports on `csr_block`: `output logic [31:0] pri_ctrl_o`, `input logic [31:0] pri_status_i`.
`E_PRI_STATUS` reads `pri_status_i`. `E_PRI_CTRL` write path is unchanged.

## 7. PRG Response Code Encoding ⚑RECONCILE

`pri_rsp_code`: `4'h0` = success (page is now present), any non-zero = failure
(`ERR_PRI_FAIL`). Matches the PCIe PRGR response-code convention (0 = Success);
lock against the DWC databook before silicon.

## 8. Directed Verification Matrix (`sim/tb_m5.sv`)

BFM: tb_m4's RC + IOMMU model extended with a PRI responder — capture
`ats_up.pri_req_valid`, optionally delay/withhold, on success first add the missing page
mapping (host page-in) then return `pri_rsp_code = 0`.

| # | Test | Stimulus | Expected |
|---|---|---|---|
| 1 | PRI disabled fallback | `PRI_CTRL = 0`, transfer to `non_present` page | abort `ERR_ATS_FAIL` (`4'h8`); zero `pri_req_valid` pulses seen |
| 2 | PRI fault & resume | H2C to non-present page, `PRI_CTRL = 1` | channel parks (`CH_STATUS.state == ST_SUSPEND`), `PRI_STATUS[7:0] == 1`; after PRG success: transfer completes, data correct, context freed (`PRI_STATUS[7:0] == 0`) |
| 3 | Channel isolation | ch0 faults (non-present), ch1 present-page; both doorbells | ch1 `done` IRQ asserts while ch0 still `ST_SUSPEND`; then ch0 completes after PRG |
| 4 | Concurrent faults | ch0 + ch1 fault on different pages | `PRI_STATUS[7:0] == 2`; both PRGs answered; both complete with correct data |
| 5 | PRG failure | `pri_rsp_code = 1` | abort with `ERR_PRI_FAIL` (`4'h9`), abort IRQ, no done IRQ |
| 6 | PRG timeout | `TIMEOUT_EN=1`, `TIMEOUT_CYCLES=4`, PRG withheld | abort with `ERR_PRI_TIMEOUT` (`4'hA`) |
| 7 | Status counters | after tests 2–6 | `PRI_STATUS[31:16]` == PRGs issued, `[15:8]` == last code, `[7:0] == 0` |

## 9. Definition of Done & Quality Gates

1. `make lint && make lint-if` — 0 errors, 0 warnings.
2. Full regression `make sim-csr && make sim-m2 && make sim-m3 && make sim-m4` passes.
3. `make sim-m5` → `[tb_m5] ALL TESTS PASSED (0 errors)`.
4. README M5 row updated with spec/plan links and sim-m5 evidence.
