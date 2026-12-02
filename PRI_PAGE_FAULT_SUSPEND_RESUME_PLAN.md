# Milestone M5 — PRI Page-Fault Suspend/Resume & Channel Isolation: Spec + Implementation Plan

## Context

README marks M5–M7 planned with "Pending design phase"; only M2–M4 have specs/plans under
`docs/superpowers/`. The user asked to create the M5 design spec and implementation plan
(following the repo's M4 document convention) — not to implement the RTL yet.

M5 scope (README + `docs/dma_architecture_spec.md` §8, §15): PRI (Page Request Interface)
page-fault suspend/resume FSM + per-channel fault isolation, so a page-faulting channel is
parked and later resumed while sibling channels keep running (exit criterion: "Page-fault
injected mid-transfer; other channels unblocked").

All facts below were verified in this session against the current HEAD (`f8feb20`).

## Verified repo facts this plan relies on

- `rtl/dma_pkg.sv` already has (M1 freeze): `PRI_CONTEXTS = 64` (line 24), `ats_pri_up_t`
  with `pri_req_valid/addr/pasid/pasid_en/rd/wr/prg_idx[8:0]` (lines 201-208),
  `ats_pri_dn_t` with `pri_req_ready`, `pri_rsp_valid`, `pri_rsp_prg_idx[8:0]`,
  `pri_rsp_code[3:0]` (lines 216-219), `ERR_PRI_FAIL = 4'h9`, `ERR_PRI_TIMEOUT = 4'hA`
  (lines 85-86), `ch_state_e::ST_SUSPEND = 3'd3` (line 257). **No message-bundle changes
  are needed for M5.**
- `rtl/blocks/ats_pri_subsys.sv` (319 lines): 64-entry fully-associative ATC with
  first-invalid/FIFO replacement (`alloc_slot`, `replace_ptr`), single translation-agent FSM
  `T_IDLE/T_REQ/T_WAIT/T_EMIT/T_FAULT` with one skid buffer (`skid_req`), `cur_req_id[7:0]`
  ATS response matching, fault drain via `fault_ch[2:0]` + `fault_abort_o`/`fault_err_o`
  (always hard-coded `ERR_ATS_FAIL`), completions pass straight through
  (`up_cpl = dn_cpl`). `pri_en` input exists but is unused. In `T_WAIT`,
  `ats_rsp.non_present` currently goes to `T_FAULT`.
- `rtl/blocks/csr_block.sv`: `E_PRI_CTRL = 12'h310` is already RW (`pri_ctrl_r`, written via
  `apply_be`, read back at line 397); `E_PRI_STATUS = 12'h314` reads `32'h0` with
  `// driven by PRI engine (TODO M5)` (line 398). `E_ATS_CTRL = 12'h300` already carries
  `[0]` ATS_EN to `ats_ctrl_o`.
- `rtl/dma_top.sv`: wires `u_ats` with `.pri_en(1'b0)` (line 185). Top has
  `ch_err_sticky[]` / `abort_pulse_cnt[]` (16-cycle abort pulse stretch) and an
  `always_comb` at lines ~101-110 that builds `ch_stat[i]` from `ch_stat_raw[i]` — the hook
  for `ST_SUSPEND`.
- `rtl/blocks/dma_channel.sv`: channels report `stat.state ∈ {ST_IDLE, ST_FETCH, ST_RUN}`;
  `stat.err` is always `ERR_NONE` (abort path comes from top via `fault_abort`). H2C: MRd
  per ≤512 B segment, tag = `{CH_ID[2:0], 3'b0, alloc_tag_ptr}` with `TAGS_PER_CH = 16`
  in-flight tags, completion reassembly via tag-indexed scoreboard + reorder RAM. C2H: MWr
  burst per ≤512 B segment, one MWr beat per core_clk cycle through the requester.
- `sim/tb_m4.sv` (683 lines) is the BFM template: `iommu_pt` queue +
  `add_iommu_mapping(vpn, ppn, pasid, pasid_en, r, w, non_present, fail)`,
  ATS handler in an `always_ff` at line ~300 that answers `ats_up.ats_req_valid` from
  `iommu_pt` (already drives `ats_dn.pri_req_ready = 1'b1`), APB helpers
  `apb_read/apb_write/check_val/clear_irq/rd_ch()/wr_ch()`, watchdog `#5000000`.
  Register addresses used: common `0x0008/0x000C`, ATS `0x9300`, ATC_INVAL `0x9304`,
  ATC_STATUS `0x9308`, ext PASID `0x9110/0x9118/0x9210`, channel blocks
  `rd_ch(n) = 0x1000+n*0x200`, `wr_ch(n) = 0x5000+n*0x200`, `CH_STATUS` = base+`0x40`,
  `INT_STATUS` = base+`0x58`.
- Repo doc convention: `docs/superpowers/specs/<date>-milestone-<m>-<slug>-design.md` +
  `docs/superpowers/plans/<date>-milestone-<m>-<slug>.md`; M4 plan header references the
  spec via a relative markdown link; each plan task has checkbox steps; README has a
  milestone checklist + table with links + a "Verification Evidence" section per milestone.
- Toolchain note: repo plan files say "Verilator 5.032+"; this machine has 5.054 whose
  IEEE-2023 static-lifetime enforcement was already fixed repo-wide (commit `e363c17`):
  block/loop locals in TB `always_ff`/`initial` must be declared `automatic`.

## Deliverables

1. `docs/superpowers/specs/2026-12-02-milestone-m5-pri-fault-isolation-design.md`
2. `docs/superpowers/plans/2026-12-02-milestone-m5-pri-fault-isolation.md`
3. README updated (M5 checkbox, table links, `make sim-m5` evidence) — **only after the
   suite passes**, as the final task of the plan.

Task 1 below creates the spec; Task 2 creates the plan document. Both documents are
reproduced verbatim so the implementer makes zero design decisions.

---

## Task 1: Write the M5 design spec

Create `docs/superpowers/specs/2026-12-02-milestone-m5-pri-fault-isolation-design.md`
with exactly this content (keep relative links, no `file:///` prefixes):

```markdown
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
```

---

## Task 2: Write the M5 implementation plan

Create `docs/superpowers/plans/2026-12-02-milestone-m5-pri-fault-isolation.md` with this
content (keep the checkbox style of the M4 plan):

```markdown
# Milestone M5 PRI Fault Suspend/Resume & Channel Isolation Implementation Plan

**Goal:** Implement the PRI page-fault suspend/resume engine inside
`rtl/blocks/ats_pri_subsys.sv`, wire `PRI_CTRL`/`PRI_STATUS` through `csr_block.sv` and
`dma_top.sv`, report `ST_SUSPEND` per channel, and verify with a directed suite
(`make sim-m5`, 7 tests).

**Architecture:** A 64-entry fault-context table and a PRI engine FSM live next to the M4
translation agent inside `ats_pri_subsys.sv`. `non_present` responses park the request,
assert per-channel suspend gating, issue a Page Request, and resume (retry ATS → ATC fill →
emit parked request) or abort (`ERR_PRI_FAIL`/`ERR_PRI_TIMEOUT`) on failure/timeout.

**Spec:** [`docs/superpowers/specs/2026-12-02-milestone-m5-pri-fault-isolation-design.md`](../specs/2026-12-02-milestone-m5-pri-fault-isolation-design.md)

## Global Constraints
- No changes to `dma_channel.sv`, `chan_arbiter.sv`, or the `ats_pri_up_t`/`ats_pri_dn_t` bundles.
- Isolation: while parked, a channel's requests are never accepted; other channels proceed.
- Verification order: `make lint && make lint-if && make sim-csr && make sim-m2 && make sim-m3 && make sim-m4 && make sim-m5`.

## Review Focus
1. A suspended channel's requests must be gated per-channel — never a global `up_req_ready = 0` while the PRI engine waits.
2. The shared ATS request-id counter must prevent two engines matching each other's responses.
3. A retry after PRG success must not loop into a second PRI fault (retry → `non_present`/`fail` ⇒ `ERR_PRI_FAIL`).
4. C2H bursts parked mid-burst must resume with the parked first beat emitted before later beats are accepted.
5. `E_PRI_STATUS` counters must be observable from APB while parked (used by tests).

### Task 1: Package types (`rtl/dma_pkg.sv`)
- [ ] Add `pri_ctx_t` and `PRI_RSP_CODE_SUCCESS = 4'h0` after `atc_status_t`; exact struct per spec §3.
### Task 2: PRI engine (`rtl/blocks/ats_pri_subsys.sv`)
- [ ] New ports: `input logic [31:0] pri_ctrl`, `output logic [NUM_CH-1:0] ch_suspend_o`, `output logic [31:0] pri_status_o`.
- [ ] Fault-context table + PRI FSM (P_IDLE/P_PAGE_REQ/P_WAIT_PRG/P_RETRY/P_XWAIT/P_RESUME) per spec §4; shared `ats_id_ctr`; per-channel `up_req_ready` gating in `T_IDLE`; `fault_code` mux for `ERR_PRI_*` vs `ERR_ATS_FAIL`.
### Task 3: CSR (`rtl/blocks/csr_block.sv`)
- [ ] New ports `pri_ctrl_o` / `pri_status_i`; `E_PRI_STATUS` reads `pri_status_i`.
### Task 4: Top wiring (`rtl/dma_top.sv`)
- [ ] `.pri_en(pri_ctrl[0])`, `.pri_ctrl(pri_ctrl)`, `.pri_status_o(pri_status)`, `.ch_suspend_o(ch_suspend)`; `ch_stat[i].state = ST_SUSPEND` override in the status `always_comb`.
### Task 5: Testbench (`sim/tb_m5.sv`)
- [ ] Copy tb_m4 BFM; add PRI responder + 7 directed tests per spec §8.
### Task 6: Makefile
- [ ] `sim-m5` target cloned from `sim-m4`.
### Task 7: Regression + README
- [ ] Full lint/regression, then README M5 row + evidence block, commit.
```

---

## Task 3: `rtl/dma_pkg.sv` — PRI context type

After the `atc_status_t` typedef (line ~166), add:

```systemverilog
  // PRI fault context (M5): one parked request awaiting host page-in.
  localparam logic [3:0] PRI_RSP_CODE_SUCCESS = 4'h0;

  typedef struct packed {
    logic          valid;
    logic [2:0]    ch;        // owning channel: req.tag[9:7]
    logic [8:0]    prg_idx;   // == context index
    logic [15:0]   timeout_cnt;
    pcie_req_bus_t req;       // parked untranslated request
  } pri_ctx_t;
```

`pcie_req_bus_t` is declared later in the package than `atc_status_t`; if Verilator rejects
the forward reference, move the `pri_ctx_t` typedef to directly after the
`pcie_req_bus_t`/`pcie_cpl_bus_t` bundle definitions (just above the ATS/PRI message
bundles) — same package, no other change.

## Task 4: `rtl/blocks/ats_pri_subsys.sv` — PRI fault engine

1. **Ports**: add
   `input logic [31:0] pri_ctrl,` (next to the `pri_en` input — keep `pri_en`),
   `output logic [NUM_CH-1:0] ch_suspend_o,`
   `output logic [31:0] pri_status_o`.
2. **State**: add below the `xlate_state_e` block:
   - `typedef enum logic [2:0] { P_IDLE, P_PAGE_REQ, P_WAIT_PRG, P_RETRY, P_XWAIT, P_RESUME } pri_state_e;`
     plus `pri_state_e p_state;`
   - `pri_ctx_t pri_ctx [PRI_CONTEXTS]; logic [PRI_CONTEXTS-1:0] pri_valid_mask;`
   - `logic [$clog2(PRI_CONTEXTS)-1:0] pri_busy_idx; logic pri_busy;` (engine's current context)
   - `logic [7:0] ats_id_ctr; logic [7:0] agent_ats_id, pri_ats_id;`
     (replace the existing `cur_req_id` usage: the agent latches `agent_ats_id <= ats_id_ctr`
     when it issues in `T_REQ` and matches `ats_dn.ats_rsp_id == agent_ats_id` in `T_WAIT`,
     incrementing `ats_id_ctr` on response; the PRI engine does the same with `pri_ats_id`
     in `P_RETRY`/`P_XWAIT`.)
   - `err_code_e fault_code;` — set to `ERR_ATS_FAIL` at the existing two `T_FAULT` entries
     and used by the `fault_err_o` always_comb (replaces the hard-coded `ERR_ATS_FAIL`).
   - `logic pri_abort; logic [2:0] pri_abort_ch; err_code_e pri_abort_code;`
3. **Parking (agent change)**: in `T_WAIT`, on `ats_dn.ats_rsp_id == agent_ats_id`:
   - if `fail || permission-denied` → existing `T_FAULT` path with `fault_code <= ERR_ATS_FAIL`;
   - else if `non_present && !pri_en` → `T_FAULT` with `ERR_ATS_FAIL` (M4 fallback);
   - else if `non_present && pri_en`:
     scan `pri_ctx` for a free slot; if found: `pri_ctx[slot] <= '{valid:1, ch:skid_req.req.tag[9:7], prg_idx:slot, timeout_cnt:'0, req:skid_req}; state <= T_IDLE; in_write_burst <= 1'b0;`
     If no free slot → `T_FAULT` with `ERR_PRI_FAIL` (table full).
4. **PRI engine FSM** (new `always_ff`, reset `p_state <= P_IDLE`):
   - `P_IDLE`: if any `pri_ctx[i].valid` → `pri_busy_idx <= i; p_state <= P_PAGE_REQ;`
   - `P_PAGE_REQ`: hold `ats_up` fields from `pri_ctx[pri_busy_idx].req` (see step 6);
     on `ats_dn.pri_req_ready` → `P_WAIT_PRG`.
   - `P_WAIT_PRG`: if `pri_ctrl[1]` (TIMEOUT_EN) and `pri_ctx[idx].timeout_cnt == {8'h0, pri_ctrl[15:8]}` → abort:
     `pri_abort <= 1; pri_abort_ch <= ch; pri_abort_code <= ERR_PRI_TIMEOUT;` free context, `P_IDLE`.
     On `ats_dn.pri_rsp_valid && (ats_dn.pri_rsp_prg_idx == pri_busy_idx)`:
     `pri_rsp_code != PRI_RSP_CODE_SUCCESS` → abort `ERR_PRI_FAIL`, free, `P_IDLE`;
     else → `P_RETRY` (keep context).
   - `P_RETRY`: when `state == T_IDLE && !up_req.valid && ats_en` → latch
     `pri_ats_id <= ats_id_ctr`, raise `pri_ats_req` (step 6), → `P_XWAIT`.
   - `P_XWAIT`: on `ats_dn.ats_rsp_valid && (ats_dn.ats_rsp_id == pri_ats_id)`:
     increment `ats_id_ctr`; if `fail || non_present` → abort `ERR_PRI_FAIL`, free, `P_IDLE`;
     else if permission denied (`is_read ? !r : !w`) → abort `ERR_ATS_FAIL`, free, `P_IDLE`;
     else: ATC fill exactly like the agent's `T_WAIT` success path (same `atc_mem[alloc_slot]`
     write, `alloc_slot`/`replace_ptr` handling shared), substitute
     `pri_ctx[idx].req.req.addr <= {trans_addr[63:12], parked addr[11:0]}`,
     `req.req.at <= AT_TRANSLATED`, → `P_RESUME`.
   - `P_RESUME`: wait for the `dn_req` mux (step 6) to hand the parked request over; on
     `dn_req_ready` acceptance free the context (`valid <= 0`) → `P_IDLE`.
   - Timeout counting: in `P_WAIT_PRG` increment `pri_ctx[pri_busy_idx].timeout_cnt` each
     cycle when `pri_ctrl[1]`.
5. **Gating & suspend/status**:
   - `always_comb`: `for (int c = 0; c < NUM_CH; c++) ch_suspend_o[c] = |(pri_valid_mask & ctx_ch_mask(c));`
     (precompute `ctx_ch_mask(c)` as the OR of `pri_ctx[k].valid && (pri_ctx[k].ch == c)`;
     simplest correct form: nested loop over contexts comparing `ch`).
   - In the `up_req_ready`/`dn_req` always_comb `T_IDLE` branch: replace the unconditional
     `up_req_ready = 1'b1` arms with
     `up_req_ready = !(ch_suspend_o[up_req.req.tag[9:7]]);` for the no-transaction and
     hit/miss-sink arms; the `atc_hit && perm_ok` emission arm keeps
     `up_req_ready = dn_req_ready && !ch_suspend_o[up_req.req.tag[9:7]]`. All `T_REQ/T_WAIT`
     arms stay as-is (global block while one ATS translation is in flight — M4 behavior).
   - `pri_status_o = {prg_cnt_r, last_rsp_code_r, ctx_count}` where `ctx_count[7:0]` is the
     popcount of `pri_valid_mask`, `last_rsp_code_r[7:0]` latches each `pri_rsp_code`, and
     `prg_cnt_r[15:0]` increments on every `P_PAGE_REQ` acceptance.
6. **Bus muxes** (modify the two existing `always_comb` blocks):
   - `ats_up`: `ats_req_*` fields come from the agent when `state == T_REQ` (priority), else
     from `pri_ctx[pri_busy_idx].req` when `p_state == P_RETRY`:
     `ats_req_valid = (state == T_REQ) || (p_state == P_RETRY)`, with the address/pasid/
     `is_write`/`id` selected accordingly (`ats_req_id = (state == T_REQ) ? agent_ats_id : pri_ats_id`).
   - `dn_req`: agent paths unchanged (`T_IDLE` hit emit, `T_EMIT`); add
     `p_state == P_RESUME` as the lowest-priority driver:
     `dn_req = pri_ctx[pri_busy_idx].req; up_req_ready = 1'b0;` and only proceed when the
     agent is not driving (`state != T_EMIT` and no hit-emit in `T_IDLE`).
7. **Abort mux**: `fault_abort_o[i]` = existing agent condition `|| (pri_abort && (pri_abort_ch == 3'(i)))`;
   `fault_err_o[i]` = agent condition ? `fault_code` : pri condition ? `pri_abort_code` : `ERR_NONE`.

## Task 5: `rtl/blocks/csr_block.sv` — PRI CSR plumbing

1. Ports: add `output logic [31:0] pri_ctrl_o` (next to `ats_ctrl_o`) and
   `input logic [31:0] pri_status_i` (next to `atc_stat_i`).
2. `assign pri_ctrl_o = pri_ctrl_r;`
3. Read mux: replace line 398's `E_PRI_STATUS` arm with `rdata = pri_status_i;`
   (keep the `E_PRI_CTRL` read arm).

## Task 6: `rtl/dma_top.sv` — wiring & ST_SUSPEND

1. Declarations near the ATS/ATC block (line ~162): `logic [31:0] pri_ctrl; logic [31:0] pri_status; logic [NUM_CH-1:0] ch_suspend;`
2. `u_ats`: `.pri_en(pri_ctrl[0]), .pri_ctrl(pri_ctrl), .ch_suspend_o(ch_suspend), .pri_status_o(pri_status)` (replacing the `.pri_en(1'b0)` line 185).
3. `u_csr`: `.pri_ctrl_o(pri_ctrl), .pri_status_i(pri_status)`.
4. In the `always_comb` that builds `ch_stat[i]` (lines ~101-110), add after the existing error override:
   `if (ch_suspend[i] && (ch_err_sticky[i] == ERR_NONE) && (abort_pulse_cnt[i] == 0)) ch_stat[i].state = ST_SUSPEND;`

## Task 7: `sim/tb_m5.sv` — directed suite

Copy `sim/tb_m4.sv` to `sim/tb_m5.sv` (rename module to `tb_m5`, update header comment).
Then:

1. **BFM PRI responder** (new `always_ff` after the ATS handler, alongside `ats_dn`):
   ```systemverilog
   // PRI responder: capture page requests; software decides when/whether to answer.
   logic               pri_rsp_pending;
   logic [8:0]         pri_rsp_idx_q;
   logic [3:0]         pri_rsp_code_q;
   int                 pri_req_count;
   bit                 pri_rsp_hold;
   int                 pri_rsp_delay;
   always_ff @(posedge core_clk or negedge core_rst_n) begin
     if (!core_rst_n) begin
       ats_dn.pri_rsp_valid <= 1'b0; ats_dn.pri_rsp_prg_idx <= '0; ats_dn.pri_rsp_code <= '0;
       pri_rsp_pending <= 1'b0; pri_req_count <= 0;
     end else begin
       ats_dn.pri_rsp_valid <= 1'b0;
       if (ats_up.pri_req_valid && ats_dn.pri_req_ready) begin
         pri_req_count++;
         if (!pri_rsp_hold && pri_rsp_delay == 0) begin
           ats_dn.pri_rsp_valid <= 1'b1;
           ats_dn.pri_rsp_prg_idx <= ats_up.pri_req_prg_idx;
           ats_dn.pri_rsp_code <= pri_rsp_code_q;
         end else begin
           pri_rsp_pending <= 1'b1; pri_rsp_idx_q <= ats_up.pri_req_prg_idx;
         end
       end else if (pri_rsp_pending && pri_rsp_delay == 0 && !pri_rsp_hold) begin
         pri_rsp_pending <= 1'b0;
         ats_dn.pri_rsp_valid <= 1'b1;
         ats_dn.pri_rsp_prg_idx <= pri_rsp_idx_q;
         ats_dn.pri_rsp_code <= pri_rsp_code_q;
       end else if (pri_rsp_delay > 0) pri_rsp_delay--;
     end
   end
   ```
   Host page-in is modeled by calling `add_iommu_mapping(...)` for the faulted VPN *before*
   answering the PRG (task `answer_pri(input logic [51:0] vpn, input logic [51:0] ppn,
   input logic [19:0] pasid, input logic pasid_en, input logic r, input logic w)` which
   adds the mapping, waits, then lets the responder emit code 0).
2. **Tests** (each test's APB sequence follows the tb_m4 templates; `E_PRI_CTRL = 20'h9310`,
   `E_PRI_STATUS = 20'h9314`):
   - **Test 1 — PRI disabled fallback**: `apb_write(20'h9300, 32'h1)` (ATS on),
     `apb_write(20'h9310, 32'h0)` (PRI off); `add_iommu_mapping(vpn 0x000F0, ppn any, ...,
     non_present=1)`; run an H2C 64 B register-mode transfer on rd_ch(0) to that VA;
     `wait (ch_irq[0])`; read `wr? no—rd_ch(0)+0x40` → `rdata[7:4] == ERR_ATS_FAIL`;
     `check_val("No page request issued", pri_req_count, 0)`; `clear_irq(0)`.
   - **Test 2 — PRI fault & resume**: `apb_write(20'h9310, 32'h1)`; map vpn `0x00100`
     with `non_present=1` (no ppn mapping yet); 64 B H2C on rd_ch(0) from `0x0010_0000`;
     instead of `wait(ch_irq)`: `wait (u_dut.ch_stat_raw[0].state == ST_SUSPEND)` — simpler:
     poll `CH_STATUS` via APB until `rdata[2:0] == 3'd3` with a bounded repeat loop
     (`repeat (200) begin apb_read(rd_ch(0)+9'h40, rdata); if (rdata[2:0] == 3'd3) break; @(posedge csr_clk); end`);
     assert `E_PRI_STATUS[7:0] == 1`; populate `host_mem` at the future PA and call
     `add_iommu_mapping(vpn 0x00100 → ppn 0x000B0, present)` then wait for the BFM to
     answer PRG (or emit `pri_rsp_code_q = 0` and clear hold); then `wait (ch_irq[0])`;
     verify data bytes in AXI RAM equal `host_mem` at the new PA;
     `check_val("PRI_STATUS active after resume", E_PRI_STATUS[7:0], 0)`.
   - **Test 3 — Channel isolation**: ch0 faults (vpn `0x00100` again invalid — invalidate
     it first via CSR `0x9304` or use a second non-present vpn `0x00110`), ch1 gets a
     present mapping; doorbell both; `wait (ch_irq[1] == 1)` while polling that rd_ch(0)
     `CH_STATUS[2:0] == ST_SUSPEND`; only then page-in + PRG for ch0; `wait (ch_irq[0])`;
     verify both channels' data.
   - **Test 4 — Concurrent faults**: two channels fault distinct vpns (`0x00120`,
     `0x00130`); `check_val("Two active contexts", E_PRI_STATUS[7:0], 2)`; answer both
     PRGs (the BFM responder services them one at a time); both transfers complete.
   - **Test 5 — PRG failure**: fault one channel; set `pri_rsp_code_q = 4'h1` before the
     response; `wait (ch_irq[ch])`; `CH_STATUS[7:4] == ERR_PRI_FAIL (4'h9)`;
     `INT_STATUS[1] == 1`, `[0] == 0`.
   - **Test 6 — PRG timeout**: `apb_write(20'h9310, 32'h0102)` (`TIMEOUT_EN=1`,
     `TIMEOUT_CYCLES=2`); set `pri_rsp_hold = 1`; fault; expect abort with
     `ERR_PRI_TIMEOUT (4'hA)`; then `pri_rsp_hold = 0`, `apb_write(20'h9310, 32'h1)`.
   - **Test 7 — Status counters**: `check_val("PRG count", E_PRI_STATUS[31:16], pri_req_count)`,
     `check_val("Last code", E_PRI_STATUS[15:8], 4'h1)`, `check_val("No active contexts", E_PRI_STATUS[7:0], 0)`.
   All `automatic` lifetime rules from commit `e363c17` apply to any new block-local
   variables in `always_ff`/`initial` blocks.
3. Watchdog: keep `#5000000` but rename the message to `[tb_m5]`.

## Task 8: `Makefile` — sim-m5 target

Clone the `sim-m4` target:

```makefile
# Milestone M5 directed simulation (PRI suspend/resume & isolation)
sim-m5:
	verilator --binary -sv --timing $(SKEL_WAIVE) \
	  -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC \
	  $(RTL) sim/axi_ram.sv sim/tb_m5.sv --top-module tb_m5 -o tb_m5
	@./obj_dir/tb_m5
```

Add `sim-m5` to the `.PHONY` line. Run targets in dependency order, not mid-flight:
`make lint && make lint-if && make sim-csr && make sim-m2 && make sim-m3 && make sim-m4`
after Tasks 3–6, then `make sim-m5` after Task 7.

## Task 9: Verification & README

1. Full suite: `make clean && make lint && make lint-if && make sim-csr && make sim-m2 && make sim-m3 && make sim-m4 && make sim-m5` — expect exit 0, `[tb_m5] ALL TESTS PASSED (0 errors)`, 0 warnings.
2. Update `README.md`:
   - `- [ ] **M5**` → `- [x] **M5**` (line 396).
   - Milestone table row M5: status `Done`, spec/plan links
     `docs/superpowers/specs/2026-12-02-milestone-m5-pri-fault-isolation-design.md` /
     `docs/superpowers/plans/2026-12-02-milestone-m5-pri-fault-isolation.md`, decisions cell:
     "Fault-context table (64) with whole-channel suspend gating, PRG-index matching,
     PRI_CTRL timeout, ERR_PRI_FAIL/ERR_PRI_TIMEOUT, ST_SUSPEND reporting".
   - New "### 5. Milestone M5 PRI Simulation (`make sim-m5`)" evidence block in
     "Verification Evidence", quoting the passing run.
3. Commit (single commit, message `feat(m5): PRI fault suspend/resume + channel isolation`);
   push is the user's call — do not push unprompted.

## Assumptions & contingencies

- `pri_rsp_code` encoding (0 = success) and the `PRI_CTRL` timeout field layout are
  vendor-region decisions marked ⚑RECONCILE; they are frozen as spec §7 / §6 for this
  milestone.
- If the ATC-fill code inside `P_XWAIT` grows unwieldy, it is acceptable to factor the
  ATC fill into a small `task automatic` inside the module (same always_ff context) —
  behavior identical.
- If Verilator flags the shared `ats_id_ctr`/skid interactions as MULTIDRIVEN, the fix is
  to keep all writes to a shared signal inside one process (the existing pattern in this
  repo, cf. commit `f8feb20`'s csr fix) — never waive the warning.
- If `wait` on hierarchical `u_dut.ch_stat_raw[0].state` is rejected by Verilator's
  `--binary`, use the APB `CH_STATUS` polling loop shown in Task 7 (already the primary
  recipe there).
