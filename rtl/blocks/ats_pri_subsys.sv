// ============================================================================
// ats_pri_subsys.sv — ATS/PASID/PRI subsystem on the merged requester path.
// Translates request addresses (ATC), issues ATS translation requests, and runs
// the PRI page-fault suspend/resume FSM. See docs/m1_ats_pri_microspec.md.
// Milestone M4: 64-entry fully associative ATC, invalidation engine, ATS agent.
// Milestone M5: PRI fault-context table + suspend/resume engine, per-channel
//               isolation gating, PRI_CTRL/PRI_STATUS plumbing.
// ============================================================================
module ats_pri_subsys #(
  parameter int unsigned NUM_CH = 8
) (
  input  logic                   core_clk,
  input  logic                   core_rst_n,
  // upstream (arbiter side)
  input  dma_pkg::pcie_req_bus_t up_req,
  output logic                   up_req_ready,
  output dma_pkg::pcie_cpl_bus_t up_cpl,
  input  logic                   up_cpl_ready,
  // downstream (PAA side)
  output dma_pkg::pcie_req_bus_t dn_req,
  input  logic                   dn_req_ready,
  input  dma_pkg::pcie_cpl_bus_t dn_cpl,
  output logic                   dn_cpl_ready,
  // ATS/PRI messages to/from PAA
  output dma_pkg::ats_pri_up_t   ats_up,
  input  dma_pkg::ats_pri_dn_t   ats_dn,
  // enables (from CSR)
  input  logic                   ats_en,
  input  logic                   pri_en,
  input  logic [31:0]            pri_ctrl,
  // CSR ATC invalidation & status interface
  input  logic [31:0]            atc_inval_reg,
  input  logic                   atc_inval_pulse,
  output dma_pkg::atc_status_t   atc_stat,
  // Channel fault reporting (M4) / suspend reporting (M5)
  output logic [NUM_CH-1:0]      fault_abort_o,
  output dma_pkg::err_code_e     fault_err_o [NUM_CH],
  output logic [NUM_CH-1:0]      ch_suspend_o,
  output logic [31:0]            pri_status_o
);
  import dma_pkg::*;

  // ==========================================================================
  // Translation Agent FSM State & Skid Buffer
  // ==========================================================================
  typedef enum logic [2:0] {
    T_PASSTHROUGH = 3'd0,
    T_IDLE        = 3'd1,
    T_REQ         = 3'd2,
    T_WAIT        = 3'd3,
    T_EMIT        = 3'd4,
    T_FAULT       = 3'd5
  } xlate_state_e;

  xlate_state_e state;
  pcie_req_bus_t skid_req;
  logic [7:0]    agent_ats_id;
  logic [2:0]    fault_ch;
  err_code_e     fault_code;
  logic          drain_fault;
  logic          in_write_burst;

  // ==========================================================================
  // PRI Fault Engine (M5)
  // ==========================================================================
  typedef enum logic [2:0] {
    P_IDLE     = 3'd0,
    P_PAGE_REQ = 3'd1,
    P_WAIT_PRG = 3'd2,
    P_RETRY    = 3'd3,
    P_XWAIT    = 3'd4,
    P_RESUME   = 3'd5
  } pri_state_e;

  pri_state_e p_state;
  pri_ctx_t   pri_ctx [PRI_CONTEXTS];
  logic [$clog2(PRI_CONTEXTS)-1:0] pri_busy_idx;
  logic [7:0] ats_id_ctr;
  logic [7:0] pri_ats_id;
  logic       pri_abort;
  logic [2:0] pri_abort_ch;
  err_code_e  pri_abort_code;
  logic [15:0] prg_cnt_r;
  logic [7:0]  last_rsp_code_r;

  // ==========================================================================
  // ATC Storage and Counters (64 entries, fully associative)
  // ==========================================================================
  atc_entry_t atc_mem [ATC_ENTRIES];
  logic [$clog2(ATC_ENTRIES)-1:0] replace_ptr;
  logic [15:0] hit_cnt_r, miss_cnt_r;

  assign atc_stat.hit_count  = hit_cnt_r;
  assign atc_stat.miss_count = miss_cnt_r;

  // Replacement / allocation slot selector
  logic [$clog2(ATC_ENTRIES)-1:0] alloc_slot;
  logic has_invalid;
  always_comb begin
    alloc_slot = replace_ptr;
    has_invalid = 1'b0;
    for (int i = ATC_ENTRIES-1; i >= 0; i--) begin
      if (!atc_mem[i].valid) begin
        alloc_slot = 6'(i);
        has_invalid = 1'b1;
      end
    end
  end

  // ==========================================================================
  // PRI fault-context allocation scan & channel suspend mask
  // ==========================================================================
  logic [$clog2(PRI_CONTEXTS)-1:0] pri_free_slot;
  logic        pri_slot_found;
  logic        pri_any_valid;
  logic [$clog2(PRI_CONTEXTS)-1:0] pri_first_idx;
  logic [7:0]  ctx_count;

  always_comb begin
    pri_free_slot = '0;
    pri_slot_found = 1'b0;
    pri_any_valid = 1'b0;
    pri_first_idx = '0;
    for (int i = PRI_CONTEXTS-1; i >= 0; i--) begin
      if (!pri_ctx[i].valid) begin
        pri_free_slot = 6'(i);
        pri_slot_found = 1'b1;
      end
      if (pri_ctx[i].valid) begin
        pri_any_valid = 1'b1;
        pri_first_idx = 6'(i);
      end
    end
  end

  always_comb begin
    ctx_count = 8'd0;
    for (int c = 0; c < NUM_CH; c++) ch_suspend_o[c] = 1'b0;
    for (int k = 0; k < PRI_CONTEXTS; k++) begin
      if (pri_ctx[k].valid) begin
        ctx_count = ctx_count + 8'd1;
        for (int c = 0; c < NUM_CH; c++) begin
          if (pri_ctx[k].ch == 3'(c)) ch_suspend_o[c] = 1'b1;
        end
      end
    end
  end

  // ==========================================================================
  // Combinatorial Tag Lookup & Permission Checking
  // ==========================================================================
  wire [51:0] req_vpn = up_req.req.addr[63:12];
  logic [ATC_ENTRIES-1:0] hit_mask;
  atc_entry_t match_entry;
  logic atc_hit;

  always_comb begin
    atc_hit = 1'b0;
    match_entry = '0;
    hit_mask = '0;
    for (int i = 0; i < ATC_ENTRIES; i++) begin
      hit_mask[i] = atc_mem[i].valid &&
                    (atc_mem[i].vpn == req_vpn) &&
                    (atc_mem[i].pasid_en == up_req.req.pasid_en) &&
                    (!up_req.req.pasid_en || (atc_mem[i].pasid == up_req.req.pasid));
      if (hit_mask[i]) begin
        atc_hit = 1'b1;
        match_entry = atc_mem[i];
      end
    end
  end

  wire perm_ok = up_req.req.is_read ? match_entry.r_perm : match_entry.w_perm;

  // Per-channel isolation: a channel owning a live fault context is gated.
  wire ch_blocked = ch_suspend_o[3'(up_req.req.tag[9:7])];

  // Agent about to sink a miss into the skid buffer (it captures this cycle).
  wire agent_will_issue = (state == T_IDLE) && ats_en && up_req.valid &&
                          !atc_hit && !ch_blocked;
  // PRI owns dn_req for the parked request while the agent is idle.
  wire pri_resume_drive = (p_state == P_RESUME) && (state == T_IDLE);
  // PRI may drive the shared ATS request path only when the agent is not.
  wire pri_retry_sel = (p_state == P_RETRY) && (state != T_REQ) && !agent_will_issue;

  // ==========================================================================
  // Invalidation Engine (Single-Cycle Flush)
  // Sources: Software CSR writes (atc_inval_pulse) or Host IOMMU (ats_dn.inval_valid)
  // ==========================================================================
  wire do_inval_csr  = atc_inval_pulse;
  wire do_inval_host = ats_dn.inval_valid;
  wire do_inval      = do_inval_csr || do_inval_host;

  wire        inval_global    = do_inval_csr ? atc_inval_reg[1] : ats_dn.inval_global;
  wire        inval_pasid_all = do_inval_csr ? atc_inval_reg[2] : 1'b0;
  wire        inval_pasid_en  = do_inval_csr ? (atc_inval_reg[2] || (atc_inval_reg[19:4] != '0)) : ats_dn.inval_pasid_en;
  wire [19:0] inval_pasid     = do_inval_csr ? {4'b0, atc_inval_reg[19:4]} : ats_dn.inval_pasid;
  wire [51:0] inval_vpn       = do_inval_csr ? {40'b0, atc_inval_reg[31:20]} : ats_dn.inval_addr[63:12];

  // Invalidation memory clear + ATC fill (agent or PRI retry)
  always_ff @(posedge core_clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
      for (int i = 0; i < ATC_ENTRIES; i++) atc_mem[i] <= '0;
      replace_ptr <= '0;
    end else if (do_inval) begin
      for (int i = 0; i < ATC_ENTRIES; i++) begin
        if (inval_global) begin
          atc_mem[i].valid <= 1'b0;
        end else if (atc_mem[i].valid) begin
          if (inval_pasid_en && (atc_mem[i].pasid == inval_pasid)) begin
            if (inval_pasid_all || (atc_mem[i].vpn == inval_vpn)) begin
              atc_mem[i].valid <= 1'b0;
            end
          end else if (!inval_pasid_en && (atc_mem[i].vpn == inval_vpn)) begin
            atc_mem[i].valid <= 1'b0;
          end
        end
      end
    end else if (state == T_WAIT && ats_dn.ats_rsp_valid && (ats_dn.ats_rsp_id == agent_ats_id)) begin
      if (!ats_dn.ats_rsp.fail && !ats_dn.ats_rsp.non_present &&
          (skid_req.req.is_read ? ats_dn.ats_rsp.r : ats_dn.ats_rsp.w)) begin
        atc_mem[alloc_slot] <= '{
          valid:    1'b1,
          pasid_en: skid_req.req.pasid_en,
          pasid:    skid_req.req.pasid,
          vpn:      skid_req.req.addr[63:12],
          ppn:      ats_dn.ats_rsp.trans_addr[63:12],
          r_perm:   ats_dn.ats_rsp.r,
          w_perm:   ats_dn.ats_rsp.w,
          priv:     ats_dn.ats_rsp.priv
        };
        if (!has_invalid) replace_ptr <= replace_ptr + 1'b1;
      end
    end else if (p_state == P_XWAIT && ats_dn.ats_rsp_valid && (ats_dn.ats_rsp_id == pri_ats_id)) begin
      if (!ats_dn.ats_rsp.fail && !ats_dn.ats_rsp.non_present &&
          (pri_ctx[pri_busy_idx].req.req.is_read ? ats_dn.ats_rsp.r : ats_dn.ats_rsp.w)) begin
        atc_mem[alloc_slot] <= '{
          valid:    1'b1,
          pasid_en: pri_ctx[pri_busy_idx].req.req.pasid_en,
          pasid:    pri_ctx[pri_busy_idx].req.req.pasid,
          vpn:      pri_ctx[pri_busy_idx].req.req.addr[63:12],
          ppn:      ats_dn.ats_rsp.trans_addr[63:12],
          r_perm:   ats_dn.ats_rsp.r,
          w_perm:   ats_dn.ats_rsp.w,
          priv:     ats_dn.ats_rsp.priv
        };
        if (!has_invalid) replace_ptr <= replace_ptr + 1'b1;
      end
    end
  end

  // ==========================================================================
  // Translation Agent FSM + PRI Fault Engine FSM
  // Both FSMs share one process so pri_ctx / ats_id_ctr have a single driver.
  // ==========================================================================
  always_ff @(posedge core_clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
      state          <= T_IDLE;
      skid_req       <= '0;
      agent_ats_id   <= '0;
      fault_ch       <= '0;
      fault_code     <= ERR_NONE;
      drain_fault    <= 1'b0;
      in_write_burst <= 1'b0;
      hit_cnt_r      <= '0;
      miss_cnt_r     <= '0;
      p_state        <= P_IDLE;
      pri_busy_idx   <= '0;
      ats_id_ctr     <= '0;
      pri_ats_id     <= '0;
      pri_abort      <= 1'b0;
      pri_abort_ch   <= '0;
      pri_abort_code <= ERR_NONE;
      prg_cnt_r      <= '0;
      last_rsp_code_r <= '0;
      for (int i = 0; i < PRI_CONTEXTS; i++) pri_ctx[i] <= '0;
    end else begin
      pri_abort <= 1'b0;

      case (state)
        T_IDLE: begin
          if (pri_resume_drive) begin
            state <= T_IDLE;
          end else if (!ats_en) begin
            state <= T_IDLE;
          end else if (up_req.valid && ch_blocked) begin
            // Suspended channel: never accept its requests while parked.
            state <= T_IDLE;
          end else if (up_req.valid) begin
            if (atc_hit && perm_ok) begin
              // Hit: translate in-flight
              if (dn_req_ready) begin
                if (!in_write_burst) hit_cnt_r <= hit_cnt_r + 1'b1;
                if (!up_req.req.is_read) in_write_burst <= !up_req.wlast;
              end
            end else if (atc_hit && !perm_ok) begin
              // Permission fault
              miss_cnt_r  <= miss_cnt_r + 1'b1;
              fault_ch    <= up_req.req.tag[9:7];
              fault_code  <= ERR_ATS_FAIL;
              drain_fault <= !up_req.req.is_read && !up_req.wlast;
              state       <= T_FAULT;
            end else begin
              // ATC miss: capture into skid buffer, issue ATS request
              miss_cnt_r   <= miss_cnt_r + 1'b1;
              skid_req     <= up_req;
              agent_ats_id <= ats_id_ctr;
              ats_id_ctr   <= ats_id_ctr + 8'd1;
              state        <= T_REQ;
            end
          end
        end

        T_REQ: begin
          if (ats_dn.ats_req_ready) begin
            state <= T_WAIT;
          end
        end

        T_WAIT: begin
          if (ats_dn.ats_rsp_valid && (ats_dn.ats_rsp_id == agent_ats_id)) begin
            if (ats_dn.ats_rsp.fail ||
                (skid_req.req.is_read ? !ats_dn.ats_rsp.r : !ats_dn.ats_rsp.w)) begin
              fault_ch    <= skid_req.req.tag[9:7];
              fault_code  <= ERR_ATS_FAIL;
              drain_fault <= !skid_req.req.is_read && !skid_req.wlast;
              state       <= T_FAULT;
            end else if (ats_dn.ats_rsp.non_present) begin
              if (pri_en && pri_slot_found) begin
                // Park the untranslated request and hand it to the PRI engine.
                pri_ctx[pri_free_slot] <= '{
                  valid:       1'b1,
                  ch:          skid_req.req.tag[9:7],
                  prg_idx:     9'(pri_free_slot),
                  timeout_cnt: '0,
                  req:         skid_req
                };
                state          <= T_IDLE;
                in_write_burst <= 1'b0;
              end else begin
                fault_ch    <= skid_req.req.tag[9:7];
                fault_code  <= pri_en ? ERR_PRI_FAIL : ERR_ATS_FAIL;
                drain_fault <= !skid_req.req.is_read && !skid_req.wlast;
                state       <= T_FAULT;
              end
            end else begin
              skid_req.req.addr <= {ats_dn.ats_rsp.trans_addr[63:12], skid_req.req.addr[11:0]};
              skid_req.req.at   <= AT_TRANSLATED;
              state             <= T_EMIT;
            end
          end
        end

        T_EMIT: begin
          if (dn_req_ready) begin
            if (!skid_req.req.is_read) in_write_burst <= !skid_req.wlast;
            state <= T_IDLE;
          end
        end

        T_FAULT: begin
          if (drain_fault) begin
            if (up_req.valid && up_req.wlast) begin
              drain_fault <= 1'b0;
              state       <= T_IDLE;
            end
          end else begin
            state <= T_IDLE;
          end
        end

        default: state <= T_IDLE;
      endcase

      // ---------------- PRI fault engine ----------------
      case (p_state)
        P_IDLE: begin
          if (ats_en && pri_any_valid) begin
            pri_busy_idx <= pri_first_idx;
            p_state      <= P_PAGE_REQ;
          end
        end

        P_PAGE_REQ: begin
          if (ats_dn.pri_req_ready) begin
            prg_cnt_r <= prg_cnt_r + 16'd1;
            p_state   <= P_WAIT_PRG;
          end
        end

        P_WAIT_PRG: begin
          if (ats_dn.pri_rsp_valid && (ats_dn.pri_rsp_prg_idx == 9'(pri_busy_idx))) begin
            last_rsp_code_r <= {4'h0, ats_dn.pri_rsp_code};
            if (ats_dn.pri_rsp_code != PRI_RSP_CODE_SUCCESS) begin
              pri_abort      <= 1'b1;
              pri_abort_ch   <= pri_ctx[pri_busy_idx].ch;
              pri_abort_code <= ERR_PRI_FAIL;
              pri_ctx[pri_busy_idx].valid <= 1'b0;
              p_state        <= P_IDLE;
            end else begin
              p_state <= P_RETRY;
            end
          end else if (pri_ctrl[1] &&
                       (pri_ctx[pri_busy_idx].timeout_cnt >= {8'h0, pri_ctrl[15:8]})) begin
            pri_abort      <= 1'b1;
            pri_abort_ch   <= pri_ctx[pri_busy_idx].ch;
            pri_abort_code <= ERR_PRI_TIMEOUT;
            pri_ctx[pri_busy_idx].valid <= 1'b0;
            p_state        <= P_IDLE;
          end else if (pri_ctrl[1]) begin
            pri_ctx[pri_busy_idx].timeout_cnt <= pri_ctx[pri_busy_idx].timeout_cnt + 16'd1;
          end
        end

        P_RETRY: begin
          if (pri_retry_sel && ats_en && ats_dn.ats_req_ready) begin
            pri_ats_id <= ats_id_ctr;
            ats_id_ctr <= ats_id_ctr + 8'd1;
            p_state    <= P_XWAIT;
          end
        end

        P_XWAIT: begin
          if (ats_dn.ats_rsp_valid && (ats_dn.ats_rsp_id == pri_ats_id)) begin
            if (ats_dn.ats_rsp.fail || ats_dn.ats_rsp.non_present) begin
              pri_abort      <= 1'b1;
              pri_abort_ch   <= pri_ctx[pri_busy_idx].ch;
              pri_abort_code <= ERR_PRI_FAIL;
              pri_ctx[pri_busy_idx].valid <= 1'b0;
              p_state        <= P_IDLE;
            end else if (pri_ctx[pri_busy_idx].req.req.is_read ?
                         !ats_dn.ats_rsp.r : !ats_dn.ats_rsp.w) begin
              pri_abort      <= 1'b1;
              pri_abort_ch   <= pri_ctx[pri_busy_idx].ch;
              pri_abort_code <= ERR_ATS_FAIL;
              pri_ctx[pri_busy_idx].valid <= 1'b0;
              p_state        <= P_IDLE;
            end else begin
              pri_ctx[pri_busy_idx].req.req.addr <=
                {ats_dn.ats_rsp.trans_addr[63:12], pri_ctx[pri_busy_idx].req.req.addr[11:0]};
              pri_ctx[pri_busy_idx].req.req.at   <= AT_TRANSLATED;
              p_state <= P_RESUME;
            end
          end
        end

        P_RESUME: begin
          if (pri_resume_drive && dn_req_ready) begin
            pri_ctx[pri_busy_idx].valid <= 1'b0;
            p_state <= P_IDLE;
          end
        end

        default: p_state <= P_IDLE;
      endcase
    end
  end

  // ==========================================================================
  // Combinatorial Datapath & Ready Generation
  // ==========================================================================
  always_comb begin
    up_req_ready = 1'b0;
    dn_req       = '0;

    if (pri_resume_drive) begin
      // Emit the parked request; the faulted channel stays blocked this cycle.
      dn_req       = pri_ctx[pri_busy_idx].req;
      up_req_ready = 1'b0;
    end else if (!ats_en) begin
      // Transparent passthrough when ATS is disabled
      dn_req       = up_req;
      up_req_ready = dn_req_ready;
    end else begin
      case (state)
        T_IDLE: begin
          if (up_req.valid && !ch_blocked && atc_hit && perm_ok) begin
            dn_req              = up_req;
            dn_req.req.addr     = {match_entry.ppn, up_req.req.addr[11:0]};
            dn_req.req.at       = AT_TRANSLATED;
            up_req_ready        = dn_req_ready;
          end else if (up_req.valid && !ch_blocked) begin
            up_req_ready        = 1'b1; // sink faulted/miss beat into FSM
          end else begin
            up_req_ready        = 1'b0; // idle or suspended channel
          end
        end

        T_REQ, T_WAIT: begin
          up_req_ready = 1'b0;
        end

        T_EMIT: begin
          dn_req       = skid_req;
          up_req_ready = 1'b0;
        end

        T_FAULT: begin
          up_req_ready = drain_fault;
        end

        default: begin
          up_req_ready = 1'b0;
        end
      endcase
    end
  end

  // ATS / PRI upstream messages to PAA
  always_comb begin
    ats_up                  = '0;
    ats_up.ats_rsp_ready    = 1'b1;
    ats_up.pri_rsp_ready    = 1'b1;

    if (state == T_REQ) begin
      ats_up.ats_req_valid    = 1'b1;
      ats_up.ats_req_addr     = {skid_req.req.addr[63:12], 12'b0};
      ats_up.ats_req_pasid    = skid_req.req.pasid;
      ats_up.ats_req_pasid_en = skid_req.req.pasid_en;
      ats_up.ats_req_is_write = !skid_req.req.is_read;
      ats_up.ats_req_id       = agent_ats_id;
    end else if (pri_retry_sel) begin
      ats_up.ats_req_valid    = 1'b1;
      ats_up.ats_req_addr     = {pri_ctx[pri_busy_idx].req.req.addr[63:12], 12'b0};
      ats_up.ats_req_pasid    = pri_ctx[pri_busy_idx].req.req.pasid;
      ats_up.ats_req_pasid_en = pri_ctx[pri_busy_idx].req.req.pasid_en;
      ats_up.ats_req_is_write = !pri_ctx[pri_busy_idx].req.req.is_read;
      ats_up.ats_req_id       = ats_id_ctr;
    end

    if (p_state == P_PAGE_REQ) begin
      ats_up.pri_req_valid    = 1'b1;
      ats_up.pri_req_addr     = {pri_ctx[pri_busy_idx].req.req.addr[63:12], 12'b0};
      ats_up.pri_req_pasid    = pri_ctx[pri_busy_idx].req.req.pasid;
      ats_up.pri_req_pasid_en = pri_ctx[pri_busy_idx].req.req.pasid_en;
      ats_up.pri_req_rd       = pri_ctx[pri_busy_idx].req.req.is_read;
      ats_up.pri_req_wr       = !pri_ctx[pri_busy_idx].req.req.is_read;
      ats_up.pri_req_prg_idx  = pri_ctx[pri_busy_idx].prg_idx;
    end
  end

  // Fault abort strobes and error codes
  always_comb begin
    for (int i = 0; i < NUM_CH; i++) begin
      fault_abort_o[i] = ((state == T_FAULT) && (fault_ch == 3'(i))) ||
                         (pri_abort && (pri_abort_ch == 3'(i)));
      if ((state == T_FAULT) && (fault_ch == 3'(i))) begin
        fault_err_o[i] = fault_code;
      end else if (pri_abort && (pri_abort_ch == 3'(i))) begin
        fault_err_o[i] = pri_abort_code;
      end else begin
        fault_err_o[i] = ERR_NONE;
      end
    end
  end

  // PRI status: [31:16] page requests issued, [15:8] last PRG code, [7:0] active contexts
  always_comb begin
    pri_status_o = {prg_cnt_r, last_rsp_code_r, ctx_count};
  end

  // Completions pass through transparently
  assign up_cpl       = dn_cpl;
  assign dn_cpl_ready = up_cpl_ready;

endmodule
