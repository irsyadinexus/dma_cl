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
