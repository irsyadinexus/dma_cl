// ============================================================================
// tb_m8.sv — Directed verification testbench for Milestone M8 (wide build).
// Built with +define+DMA_DATA_WIDTH=1024. Validates:
//   Test 1: wide RX straddled completion integrity (2 TLP slots per beat)
//   Test 2: wide TX write beats (128 B per MWr beat, 4 beats per 512 B)
//   Test 3: BDP outstanding-read sizing (stall at depth 4, none at 256)
//   Test 4: ATC hit-under-miss (sibling progresses during a held ATS response)
//   Test 5: link-window and doorbell->IRQ throughput >= 90% of x16 line rate
//   Test 6: wide stream-out beats (128 B, full TKEEP, TLAST, TUSER)
//   Test 7: end-to-end (doorbell -> IRQ) >= 90% of x16 line rate
// ============================================================================
module tb_m8;
  import dma_pkg::*;

  localparam int NRD = NUM_RD_CH;
  localparam int NWR = NUM_WR_CH;
  localparam int NCH = NRD + NWR;
  localparam int HOST_MEM_SIZE = 1024 * 1024; // 1 MB host memory model

  // Clocks and resets
  logic core_clk = 0, core_rst_n = 0;
  logic axi_clk  = 0, axi_rst_n  = 0;
  logic csr_clk  = 0, csr_rst_n  = 0;

  always #1.0  core_clk = ~core_clk; // 500 MHz
  always #1.25 axi_clk  = ~axi_clk;  // 400 MHz
  always #5.0  csr_clk  = ~csr_clk;  // 100 MHz

  // Host PCIe Transaction Buses
  pcie_req_bus_t host_req;
  logic          host_req_ready;
  pcie_cpl_bus_t host_cpl;
  logic          host_cpl_ready;

  // Host APB Slave Interface
  logic [19:0] s_apb_paddr;
  logic        s_apb_psel;
  logic        s_apb_penable;
  logic        s_apb_pwrite;
  logic [31:0] s_apb_pwdata;
  logic [3:0]  s_apb_pstrb;
  logic [31:0] s_apb_prdata;
  logic        s_apb_pready;
  logic        s_apb_pslverr;

  // Device AXI4-MM Buses
  axi_mm_m2s_t dev_mm_m2s     [NCH];
  axi_mm_s2m_t dev_mm_s2m     [NCH];

  // Device AXI4-Stream Buses
  axis_data_t  dev_st_o       [NCH];
  logic        dev_st_o_ready [NCH];
  axis_data_t  dev_st_i       [NCH];
  logic        dev_st_i_ready [NCH];

  // Interrupts
  logic        ch_irq         [NCH];
  ch_msi_t     ch_msi         [NCH];

  // ATS / PRI sideband interfaces
  ats_pri_up_t ats_up;
  ats_pri_dn_t ats_dn;

  // Host memory array
  logic [7:0] host_mem [HOST_MEM_SIZE];

  // Last captured host request attributes for checking
  at_e                 last_req_at;
  logic                last_req_ns;
  logic [63:0]         last_req_addr;
  logic [PASID_W-1:0]  last_req_pasid;
  logic                last_req_pasid_en;

  int errors = 0;

  // ==========================================================================
  // DUT Instantiation
  // ==========================================================================
  dma_top u_dut (
    .core_clk       (core_clk),
    .core_rst_n     (core_rst_n),
    .axi_clk        (axi_clk),
    .axi_rst_n      (axi_rst_n),
    .csr_clk        (csr_clk),
    .csr_rst_n      (csr_rst_n),
    .host_req       (host_req),
    .host_req_ready (host_req_ready),
    .host_cpl       (host_cpl),
    .host_cpl_ready (host_cpl_ready),
    .s_apb_paddr    (s_apb_paddr),
    .s_apb_psel     (s_apb_psel),
    .s_apb_penable  (s_apb_penable),
    .s_apb_pwrite   (s_apb_pwrite),
    .s_apb_pwdata   (s_apb_pwdata),
    .s_apb_pstrb    (s_apb_pstrb),
    .s_apb_prdata   (s_apb_prdata),
    .s_apb_pready   (s_apb_pready),
    .s_apb_pslverr  (s_apb_pslverr),
    .dev_mm_m2s     (dev_mm_m2s),
    .dev_mm_s2m     (dev_mm_s2m),
    .dev_st_o       (dev_st_o),
    .dev_st_o_ready (dev_st_o_ready),
    .dev_st_i       (dev_st_i),
    .dev_st_i_ready (dev_st_i_ready),
    .ch_irq         (ch_irq),
    .ch_msi         (ch_msi),
    .ats_up         (ats_up),
    .ats_dn         (ats_dn)
  );

  // 8 Device AXI RAM models
  genvar k;
  generate
    for (k = 0; k < NCH; k++) begin : g_rams
      axi_ram u_ram_inst (
        .clk       (axi_clk),
        .rst_n     (axi_rst_n),
        .s_axi_m2s (dev_mm_m2s[k]),
        .s_axi_s2m (dev_mm_s2m[k])
      );
      assign dev_st_o_ready[k] = st_ready[k];
      assign dev_st_i[k]       = st_src_beat[k];
    end
  endgenerate

  task automatic ram_write_byte(int ch, logic [63:0] addr, logic [7:0] data);
    case (ch)
      0: g_rams[0].u_ram_inst.write_byte(addr, data);
      1: g_rams[1].u_ram_inst.write_byte(addr, data);
      2: g_rams[2].u_ram_inst.write_byte(addr, data);
      3: g_rams[3].u_ram_inst.write_byte(addr, data);
      4: g_rams[4].u_ram_inst.write_byte(addr, data);
      5: g_rams[5].u_ram_inst.write_byte(addr, data);
      6: g_rams[6].u_ram_inst.write_byte(addr, data);
      7: g_rams[7].u_ram_inst.write_byte(addr, data);
      default: ;
    endcase
  endtask

  function automatic logic [7:0] ram_read_byte(int ch, logic [63:0] addr);
    case (ch)
      0: return g_rams[0].u_ram_inst.read_byte(addr);
      1: return g_rams[1].u_ram_inst.read_byte(addr);
      2: return g_rams[2].u_ram_inst.read_byte(addr);
      3: return g_rams[3].u_ram_inst.read_byte(addr);
      4: return g_rams[4].u_ram_inst.read_byte(addr);
      5: return g_rams[5].u_ram_inst.read_byte(addr);
      6: return g_rams[6].u_ram_inst.read_byte(addr);
      7: return g_rams[7].u_ram_inst.read_byte(addr);
      default: return 8'h00;
    endcase
  endfunction

  // ==========================================================================
  // Host PCIe BFM: request capture, write sink, multi-outstanding read queue.
  // Each read request may be delayed (emulated RTT) and each completion beat
  // carries up to CPL_SLOTS TLP payload slots (wide build: 2 x 64B).
  // ==========================================================================
  assign host_req_ready = 1'b1;

  int cyc = 0;
  always_ff @(posedge core_clk) cyc <= cyc + 1;

  typedef struct {
    logic [63:0]     addr;   // next beat address
    logic [12:0]     rem;    // bytes left in this read request
    logic [TAG_W-1:0] tag;
    int              start;  // cycle at which the first completion beat may start
  } rdq_t;

  rdq_t rdq [$];
  int   cpl_latency = 0;        // emulated request->completion latency (cycles)
  int   cpl_beats = 0;          // completion beats driven
  int   cpl_slots = 0;          // TLP slots delivered
  int   mw_beats  = 0;          // write beats accepted
  logic cpl_slot1_data_ok = 1'b1;
  logic win_reset = 1'b0;       // test-controlled measurement window reset
  int   win_first = -1, win_last = 0;

  // Single writer: captures requests, pushes reads, retires completion beats.
  always_ff @(posedge core_clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
      last_req_at       <= AT_UNTRANSLATED;
      last_req_ns       <= 1'b0;
      last_req_addr     <= '0;
      last_req_pasid    <= '0;
      last_req_pasid_en <= 1'b0;
      cpl_beats <= 0;
      cpl_slots <= 0;
      mw_beats  <= 0;
      cpl_slot1_data_ok <= 1'b1;
      win_first <= -1;
      win_last  <= 0;
      host_cpl <= '0;
    end else begin
      if (win_reset) begin
        win_first <= -1;
        win_last  <= 0;
      end
      // Retire an accepted completion beat (advance/pop the queue head).
      if (host_cpl.valid && host_cpl_ready && (rdq.size() > 0)) begin
        automatic int unsigned nbytes;
        nbytes = (rdq[0].rem >= 13'(BEAT_BYTES)) ? BEAT_BYTES : int'(rdq[0].rem);
        cpl_beats <= cpl_beats + 1;
        cpl_slots <= cpl_slots + 1 + (host_cpl.slot1_valid ? 1 : 0);
        if (win_first < 0) win_first <= cyc;
        win_last <= cyc;
        if (host_cpl.slot1_valid) begin
          for (int i = 0; i < TLP_BYTES; i++) begin
            automatic logic [7:0] bt;
            bt = 8'((host_cpl.rdata >> SLOT_W) >> (8*i));
            if (bt !== host_mem[(int'(rdq[0].addr) + 64 + i) % HOST_MEM_SIZE])
              cpl_slot1_data_ok <= 1'b0;
          end
        end
        if (rdq[0].rem <= 13'(nbytes)) begin
          rdq.pop_front();
        end else begin
          rdq[0].addr = rdq[0].addr + 64'(nbytes);
          rdq[0].rem  = rdq[0].rem - 13'(nbytes);
        end
      end

      // Registered completion beat for the next cycle. The queue head only
      // advances on acceptance, so the same head is re-driven until taken.
      host_cpl <= '0;
      if ((rdq.size() > 0) && (cyc >= rdq[0].start)) begin
        automatic int unsigned nbytes;
        nbytes = (rdq[0].rem >= 13'(BEAT_BYTES)) ? BEAT_BYTES : int'(rdq[0].rem);
        host_cpl.valid           <= 1'b1;
        host_cpl.meta.tag        <= rdq[0].tag;
        host_cpl.meta.byte_count <= rdq[0].rem;
        host_cpl.meta.lower_addr <= rdq[0].addr[6:0];
        host_cpl.meta.status     <= CPL_SC;
        host_cpl.meta.last       <= (rdq[0].rem <= 13'(nbytes));
        for (int i = 0; i < BEAT_BYTES; i++) begin
          if (i < nbytes) begin
            automatic int unsigned off = (int'(rdq[0].addr) + i) % HOST_MEM_SIZE;
            host_cpl.rdata[8*i +: 8] <= host_mem[off];
          end
        end
        host_cpl.slot1_valid <= (CPL_SLOTS == 2) && (nbytes > TLP_BYTES);
        if (CPL_SLOTS == 2) begin
          host_cpl.meta1.tag        <= rdq[0].tag;
          host_cpl.meta1.byte_count <= rdq[0].rem;
          host_cpl.meta1.lower_addr <= rdq[0].addr[6:0] + 7'd64;
          host_cpl.meta1.status     <= CPL_SC;
          host_cpl.meta1.last       <= (rdq[0].rem <= 13'(nbytes));
        end
      end

      // Capture a new request.
      if (host_req.valid && host_req_ready) begin
        last_req_at       <= host_req.req.at;
        last_req_ns       <= host_req.req.no_snoop;
        last_req_addr     <= host_req.req.addr;
        last_req_pasid    <= host_req.req.pasid;
        last_req_pasid_en <= host_req.req.pasid_en;
        if (host_req.req.is_read) begin
          rdq_t e;
          e.addr  = host_req.req.addr;
          e.rem   = host_req.req.len_bytes;
          e.tag   = host_req.req.tag;
          e.start = cyc + cpl_latency;
          rdq.push_back(e);
        end else begin
          mw_beats <= mw_beats + 1;
          for (int i = 0; i < BEAT_BYTES; i++) begin
            automatic int unsigned off = (int'(host_req.req.addr) + i) % HOST_MEM_SIZE;
            host_mem[off] <= host_req.wdata[8*i +: 8];
          end
        end
      end
    end
  end


  // Doorbell timestamp for the doorbell -> done-IRQ throughput metric.
  int last_doorbell_cyc = 0;

  // ==========================================================================
  // AXI4-Stream Sink / Source BFMs (M6)
  // ==========================================================================
  logic       st_ready     [NCH];
  axis_data_t st_src_beat  [NCH];
  axis_data_t st_rec       [NCH][8];
  int         st_count     [NCH];
  int         mm_act       [NCH];
  int         ats_req_count = 0;
  logic [STRB_WIDTH-1:0] keep_full = '1;

  generate
    for (genvar k = 0; k < NCH; k++) begin : g_st_mon
      always_ff @(posedge core_clk or negedge core_rst_n) begin
        if (!core_rst_n) begin
          st_count[k] <= 0;
          mm_act[k]   <= 0;
        end else begin
          if (dev_st_o[k].tvalid && dev_st_o_ready[k] && (st_count[k] < 8)) begin
            st_rec[k][st_count[k]] <= dev_st_o[k];
            st_count[k]            <= st_count[k] + 1;
          end
          if (dev_mm_m2s[k].awvalid || dev_mm_m2s[k].wvalid ||
              dev_mm_m2s[k].arvalid) mm_act[k] <= mm_act[k] + 1;
        end
      end
    end
  endgenerate

  // st_ready defaults on (tests may stall a channel)
  initial begin
    for (int k = 0; k < NCH; k++) begin
      st_ready[k]     = 1'b1;
      st_src_beat[k]  = '0;
      st_count[k]     = 0;
      mm_act[k]       = 0;
    end
  end

  // ==========================================================================
  // IOMMU Behavioral Model (Page Table & ATS Req/Rsp Engine)
  // ==========================================================================
  typedef struct {
    logic        valid;
    logic        pasid_en;
    logic [19:0] pasid;
    logic [51:0] vpn;
    logic [51:0] ppn;
    logic        r_perm;
    logic        w_perm;
    logic        priv;
    logic        non_present;
    logic        fail;
  } iommu_page_t;

  iommu_page_t iommu_pt [$];

  task automatic add_iommu_mapping(
    input logic [51:0] vpn,
    input logic [51:0] ppn,
    input logic [19:0] pasid,
    input logic        pasid_en,
    input logic        r_perm,
    input logic        w_perm,
    input logic        non_present = 1'b0,
    input logic        fail = 1'b0
  );
    iommu_page_t p;
    p.valid       = 1'b1;
    p.pasid_en    = pasid_en;
    p.pasid       = pasid;
    p.vpn         = vpn;
    p.ppn         = ppn;
    p.r_perm      = r_perm;
    p.w_perm      = w_perm;
    p.priv        = 1'b0;
    p.non_present = non_present;
    p.fail        = fail;
    iommu_pt.push_back(p);
  endtask

  task automatic inject_host_inval(
    input logic [51:0] vpn,
    input logic [19:0] pasid,
    input logic        pasid_en,
    input logic        global_inv
  );
    @(negedge core_clk);
    ats_dn.inval_valid    = 1'b1;
    ats_dn.inval_global   = global_inv;
    ats_dn.inval_pasid_en = pasid_en;
    ats_dn.inval_pasid    = pasid;
    ats_dn.inval_addr     = {vpn, 12'b0};
    @(negedge core_clk);
    ats_dn.inval_valid    = 1'b0;
  endtask

  // ==========================================================================
  // ATS Translation Handler (optional per-VPN response delay for SVM tests)
  // ==========================================================================
  logic [51:0] ats_delay_vpn    = 52'hFFFF_FFFF;
  int          ats_delay_cycles = 0;
  logic        ats_pend;
  int          ats_pend_cnt;
  logic [7:0]  ats_pend_id;
  ats_rsp_t    ats_pend_rsp;

  always_ff @(posedge core_clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
      ats_dn.ats_req_ready  <= 1'b1;
      ats_dn.ats_rsp_valid  <= 1'b0;
      ats_dn.ats_rsp_id     <= '0;
      ats_dn.ats_rsp        <= '0;
      ats_dn.pri_req_ready  <= 1'b1;
      ats_dn.inval_valid    <= 1'b0;
      ats_dn.inval_pasid    <= '0;
      ats_dn.inval_pasid_en <= 1'b0;
      ats_dn.inval_global   <= 1'b0;
      ats_dn.inval_addr     <= '0;
      ats_pend     <= 1'b0;
      ats_pend_cnt <= 0;
      ats_pend_id  <= '0;
      ats_pend_rsp <= '0;
    end else begin
      ats_dn.ats_req_ready <= 1'b1;
      ats_dn.ats_rsp_valid <= 1'b0;

      if (ats_up.ats_req_valid && ats_dn.ats_req_ready) begin
        automatic int match_idx = -1;
        automatic logic [51:0] req_vpn;
        automatic ats_rsp_t rsp;
        ats_req_count <= ats_req_count + 1;
        req_vpn = ats_up.ats_req_addr[63:12];
        rsp = '0;
        rsp.size = 64'h1000;

        for (int i = iommu_pt.size() - 1; i >= 0; i--) begin
          if (iommu_pt[i].valid && (iommu_pt[i].vpn == req_vpn) &&
              (!iommu_pt[i].pasid_en || (iommu_pt[i].pasid == ats_up.ats_req_pasid))) begin
            match_idx = i;
            break;
          end
        end

        if (match_idx >= 0) begin
          rsp.trans_addr  = {iommu_pt[match_idx].ppn, 12'b0};
          rsp.r           = iommu_pt[match_idx].r_perm;
          rsp.w           = iommu_pt[match_idx].w_perm;
          rsp.priv        = iommu_pt[match_idx].priv;
          rsp.non_present = iommu_pt[match_idx].non_present;
          rsp.fail        = iommu_pt[match_idx].fail;
        end else begin
          rsp.fail = 1'b1;
        end

        if ((ats_delay_cycles != 0) && (req_vpn == ats_delay_vpn)) begin
          ats_pend     <= 1'b1;
          ats_pend_cnt <= ats_delay_cycles;
          ats_pend_id  <= ats_up.ats_req_id;
          ats_pend_rsp <= rsp;
        end else begin
          ats_dn.ats_rsp_valid <= 1'b1;
          ats_dn.ats_rsp_id    <= ats_up.ats_req_id;
          ats_dn.ats_rsp       <= rsp;
        end
      end else if (ats_pend) begin
        if (ats_pend_cnt != 0) begin
          ats_pend_cnt <= ats_pend_cnt - 1;
        end else begin
          ats_dn.ats_rsp_valid <= 1'b1;
          ats_dn.ats_rsp_id    <= ats_pend_id;
          ats_dn.ats_rsp       <= ats_pend_rsp;
          ats_pend             <= 1'b0;
        end
      end
    end
  end

  // ==========================================================================
  // PRI Page-Request Responder BFM
  // Captures page requests into a ring; the test decides when to answer by
  // lowering pri_rsp_hold after modelling the host page-in.
  // ==========================================================================
  localparam int PRI_QUEUE_DEPTH = 16;

  logic [8:0] pri_q_mem   [PRI_QUEUE_DEPTH];
  int         pri_q_head  = 0;
  int         pri_q_tail  = 0;
  int         pri_req_count = 0;
  logic       pri_rsp_hold  = 1'b1;
  logic [3:0] pri_rsp_code_q = 4'h0;

  always_ff @(posedge core_clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
      ats_dn.pri_rsp_valid   <= 1'b0;
      ats_dn.pri_rsp_prg_idx <= '0;
      ats_dn.pri_rsp_code    <= '0;
      pri_q_head <= 0;
      pri_q_tail <= 0;
      pri_req_count <= 0;
    end else begin
      ats_dn.pri_rsp_valid <= 1'b0;
      if (ats_up.pri_req_valid && ats_dn.pri_req_ready) begin
        pri_req_count <= pri_req_count + 1;
        pri_q_mem[pri_q_tail % PRI_QUEUE_DEPTH] <= ats_up.pri_req_prg_idx;
        pri_q_tail <= pri_q_tail + 1;
      end else if (!pri_rsp_hold && (pri_q_tail != pri_q_head)) begin
        ats_dn.pri_rsp_valid   <= 1'b1;
        ats_dn.pri_rsp_prg_idx <= pri_q_mem[pri_q_head % PRI_QUEUE_DEPTH];
        ats_dn.pri_rsp_code    <= pri_rsp_code_q;
        pri_q_head <= pri_q_head + 1;
      end
    end
  end

  // Answer the oldest queued page request with `code`, then re-arm the hold.
  task automatic answer_pri(input logic [3:0] code);
    int guard = 0;
    pri_rsp_code_q = code;
    while ((pri_q_head == pri_q_tail) && (guard < 50000)) begin
      @(posedge core_clk);
      guard++;
    end
    if (pri_q_head == pri_q_tail) begin
      $display("  [FAIL] PRI responder: page request never arrived");
      errors++;
      return;
    end
    pri_rsp_hold = 1'b0;
    guard = 0;
    while ((pri_q_head != pri_q_tail) && (guard < 50000)) begin
      @(posedge core_clk);
      guard++;
    end
    pri_rsp_hold = 1'b1;
  endtask

  // ==========================================================================
  // APB Tasks
  // ==========================================================================
  task automatic apb_write(input logic [19:0] addr, input logic [31:0] data);
    @(negedge csr_clk);
    s_apb_psel    = 1;
    s_apb_pwrite  = 1;
    s_apb_paddr   = addr;
    s_apb_pwdata  = data;
    s_apb_pstrb   = 4'hF;
    s_apb_penable = 0;
    @(negedge csr_clk);
    s_apb_penable = 1;
    @(negedge csr_clk);
    s_apb_psel    = 0;
    s_apb_penable = 0;
    s_apb_pwrite  = 0;
  endtask

  task automatic apb_read(input logic [19:0] addr, output logic [31:0] data);
    @(negedge csr_clk);
    s_apb_psel    = 1;
    s_apb_pwrite  = 0;
    s_apb_paddr   = addr;
    s_apb_penable = 0;
    @(negedge csr_clk);
    s_apb_penable = 1;
    @(negedge csr_clk);
    data          = s_apb_prdata;
    s_apb_psel    = 0;
    s_apb_penable = 0;
  endtask

  task automatic clear_irq(input int ch);
    int timeout = 0;
    for (int tries = 0; tries < 4; tries++) begin
      if (ch < NRD) apb_write(20'h1000 + ch*20'h200 + 9'h54, 32'h7);
      else          apb_write(20'h5000 + (ch-NRD)*20'h200 + 9'h54, 32'h7);
      repeat (4) @(posedge csr_clk);
      if (ch_irq[ch] !== 1'b1) break;
    end
    timeout = 0;
    while (ch_irq[ch] == 1'b1 && timeout < 200) begin
      @(posedge csr_clk);
      timeout++;
    end
  endtask

  // Channel helper addresses
  function automatic logic [19:0] rd_ch(input int n); return 20'h1000 + n*20'h200; endfunction
  function automatic logic [19:0] wr_ch(input int n); return 20'h5000 + n*20'h200; endfunction

  // Verification assert helper
  task automatic check_val(input string msg, input logic [63:0] got, input logic [63:0] exp);
    if (got !== exp) begin
      $display("  [FAIL] %s: got=%016x exp=%016x", msg, got, exp);
      errors++;
    end else begin
      $display("  [OK]   %s = %08x", msg, got[31:0]);
    end
  endtask

  // ==========================================================================
  // Test Sequences
  // ==========================================================================
  // ==========================================================================
  // Milestone M7 Helpers & Directed Sequences (wide build)
  // ==========================================================================
  function automatic logic [19:0] ch_base(input int ch);
    return (ch < NRD) ? (20'h1000 + ch*20'h200) : (20'h5000 + (ch-NRD)*20'h200);
  endfunction

  task automatic wait_irq(input int ch);
    int guard = 0;
    while ((ch_irq[ch] !== 1'b1) && (guard < 400000)) begin
      @(posedge csr_clk);
      guard++;
    end
    check_val($sformatf("ch%0d IRQ", ch), ch_irq[ch], 1);
  endtask

  task automatic start_h2c_sz(input int ch, input logic [31:0] va,
                              input logic [31:0] dar, input logic [31:0] size);
    apb_write(rd_ch(ch) + 9'h00, 32'h0);
    repeat (4) @(posedge core_clk);
    apb_write(rd_ch(ch) + 9'h20, va);
    apb_write(rd_ch(ch) + 9'h24, 32'h0);
    apb_write(rd_ch(ch) + 9'h28, dar);
    apb_write(rd_ch(ch) + 9'h2C, 32'h0);
    apb_write(rd_ch(ch) + 9'h1C, size);
    apb_write(rd_ch(ch) + 9'h00, 32'h1);
    last_doorbell_cyc = cyc;
    apb_write(rd_ch(ch) + 9'h04, 32'h1);
  endtask

  task automatic start_c2h_sz(input int ch, input logic [31:0] sar,
                              input logic [31:0] va, input logic [31:0] size);
    apb_write(ch_base(ch) + 9'h00, 32'h0);
    repeat (4) @(posedge core_clk);
    apb_write(ch_base(ch) + 9'h20, sar);
    apb_write(ch_base(ch) + 9'h24, 32'h0);
    apb_write(ch_base(ch) + 9'h28, va);
    apb_write(ch_base(ch) + 9'h2C, 32'h0);
    apb_write(ch_base(ch) + 9'h1C, size);
    apb_write(ch_base(ch) + 9'h00, 32'h1);
    last_doorbell_cyc = cyc;
    apb_write(ch_base(ch) + 9'h04, 32'h1);
  endtask

  task automatic wait_irq_t(input int ch, input int limit);
    int guard = 0;
    while ((ch_irq[ch] !== 1'b1) && (guard < limit)) begin
      @(posedge csr_clk);
      guard++;
    end
    check_val($sformatf("ch%0d IRQ", ch), ch_irq[ch], 1);
  endtask

  task automatic fill_host(input int unsigned addr, int n, logic [7:0] seed);
    for (int i = 0; i < n; i++) host_mem[(addr + i) % HOST_MEM_SIZE] = 8'(seed + i[7:0]);
  endtask

  task automatic check_ram(input int ch, input logic [63:0] addr, int n,
                           input logic [7:0] seed, input string label);
    automatic int bad;
    bad = 0;
    for (int i = 0; i < n; i++) begin
      if (ram_read_byte(ch, addr + 64'(i)) !== 8'(seed + i[7:0])) bad++;
    end
    check_val(label, bad, 0);
  endtask

  function automatic int check_host(int unsigned addr, int n, logic [7:0] seed);
    int bad;
    bad = 0;
    for (int i = 0; i < n; i++) begin
      if (host_mem[(addr + i) % HOST_MEM_SIZE] !== 8'(seed + i[7:0])) bad++;
    end
    return bad;
  endfunction

  task automatic fill_ram_pat(int ch, logic [63:0] addr, int n, logic [7:0] seed);
    for (int i = 0; i < n; i++) ram_write_byte(ch, addr + 64'(i), 8'(seed + i[7:0]));
  endtask

  initial begin
    logic [31:0] rdata;
    int          b0, s0, t0, dt, bytes;
    int          stall0;
    $display("=======================================================");
    $display(" [tb_m8] Starting Milestone M8 Verification Suite (DATA_WIDTH=%0d)...",
             DATA_WIDTH);
    $display("=======================================================");

    core_rst_n = 0; axi_rst_n = 0; csr_rst_n = 0;
    s_apb_psel = 0; s_apb_penable = 0; s_apb_pwrite = 0;
    repeat (10) @(posedge csr_clk);
    core_rst_n = 1; axi_rst_n = 1; csr_rst_n = 1;
    repeat (5) @(posedge csr_clk);

    apb_write(20'h0008, 32'h1);   // RD_ENGINE_EN
    apb_write(20'h000C, 32'h1);   // WR_ENGINE_EN
    apb_write(20'h9300, 32'h1);   // ATS_EN
    apb_write(20'h9310, 32'h1);   // PRI_EN
    apb_write(20'h9338, 32'h1);   // ECC check on

    // --------------------------------------------------------------------
    // Test 1: wide RX straddled completion integrity
    // --------------------------------------------------------------------
    $display("\n--- Test 1: Wide RX Straddle Integrity ---");
    add_iommu_mapping(52'h00100, 52'h000B0, 20'h0, 1'b0, 1'b1, 1'b1);
    fill_host(32'h000B_0000, 512, 8'hC0);
    b0 = cpl_beats;
    s0 = cpl_slots;
    start_h2c_sz(0, 32'h0010_0000, 32'h0001_0000, 32'd512);
    wait_irq(0);
    check_val("request beats (512B)", cpl_beats - b0, 512 / BEAT_BYTES);
    check_val("straddled TLP slots", cpl_slots - s0, 512 / TLP_BYTES);
    check_ram(0, 64'h0001_0000, 512, 8'hC0, "wide RX 512B byte-exact");
    check_val("slot1 carried data", cpl_slot1_data_ok, 1);
    clear_irq(0);

    // --------------------------------------------------------------------
    // Test 2: wide TX write beats
    // --------------------------------------------------------------------
    $display("\n--- Test 2: Wide TX Write Beats ---");
    add_iommu_mapping(52'h00200, 52'h000C0, 20'h0, 1'b0, 1'b1, 1'b1);
    fill_ram_pat(4, 64'h0002_0000, 512, 8'h40);
    b0 = mw_beats;
    start_c2h_sz(4, 32'h0002_0000, 32'h0020_0000, 32'd512);
    wait_irq(4);
    check_val("TX beats (512B / BEAT)", mw_beats - b0, 512 / BEAT_BYTES);
    check_val("TX host bytes", check_host(32'h000C_0000, 512, 8'h40), 0);
    clear_irq(4);

    // --------------------------------------------------------------------
    // Test 3: BDP sizing (held completions)
    // --------------------------------------------------------------------
    $display("\n--- Test 3: BDP Sizing ---");
    add_iommu_mapping(52'h00300, 52'h000D0, 20'h0, 1'b0, 1'b1, 1'b1);
    add_iommu_mapping(52'h00301, 52'h000D1, 20'h0, 1'b0, 1'b1, 1'b1);
    fill_host(32'h000D_0000, 8192, 8'h10);
    cpl_latency = 60;
    apb_write(20'h9340, 32'h0001_0004);           // enable, depth = 4 requests
    apb_read(20'h9344, rdata); stall0 = rdata[15:0];
    start_h2c_sz(0, 32'h0030_0000, 32'h0003_0000, 32'd8192);
    wait_irq_t(0, 800000);
    apb_read(20'h9344, rdata);
    check_val("BDP stall with depth=4", (rdata[15:0] > stall0), 1);
    check_val("BDP peak clamped at depth", rdata[31:16], 4);
    check_ram(0, 64'h0003_0000, 8192, 8'h10, "BDP depth=4 data");
    clear_irq(0);

    apb_write(20'h9340, 32'h0001_0100);           // depth = 256
    apb_read(20'h9344, rdata); stall0 = rdata[15:0];
    start_h2c_sz(0, 32'h0030_0000, 32'h0004_0000, 32'd8192);
    wait_irq_t(0, 800000);
    apb_read(20'h9344, rdata);
    check_val("BDP no stall at depth=256", rdata[15:0] - stall0, 0);
    check_ram(0, 64'h0004_0000, 8192, 8'h10, "BDP depth=256 data");
    cpl_latency = 0;
    clear_irq(0);

    // --------------------------------------------------------------------
    // Test 4: ATC hit-under-miss
    // --------------------------------------------------------------------
    $display("\n--- Test 4: SVM Hit-Under-Miss ---");
    add_iommu_mapping(52'h00400, 52'h000E0, 20'h0, 1'b0, 1'b1, 1'b1);
    add_iommu_mapping(52'h00500, 52'h000F0, 20'h0, 1'b0, 1'b1, 1'b1, 1'b1); // non-present
    add_iommu_mapping(52'h00600, 52'h00100, 20'h0, 1'b0, 1'b1, 1'b1, 1'b1); // non-present
    fill_host(32'h000E_0000, 512, 8'h30);
    fill_host(32'h000F_0000, 512, 8'h70);
    fill_host(32'h0010_0000, 512, 8'h50);
    // Prefill the ATC with the 0x00400 page (ch1).
    start_h2c_sz(1, 32'h0040_0000, 32'h0006_0000, 32'd512);
    wait_irq(1);
    clear_irq(1);

    ats_delay_vpn    = 52'h00500;
    ats_delay_cycles = 300;
    apb_read(20'h934C, rdata); stall0 = rdata[15:0];
    start_h2c_sz(0, 32'h0050_0000, 32'h0005_0000, 32'd512); // miss, held ATS rsp
    repeat (20) @(posedge core_clk);
    t0 = cyc;
    start_h2c_sz(1, 32'h0040_0000, 32'h0006_0100, 32'd512); // ATC hit sibling
    wait_irq_t(1, 400);
    dt = cyc - t0;
    $display("  [INFO] HUM-on sibling completed in %0d core cycles", dt);
    check_val("HUM sibling beat ATS hold", (dt < 300), 1);
    check_val("miss channel not done", ch_irq[0], 0);
    apb_read(20'h934C, rdata);
    check_val("HUM served count > 0", (rdata[31:16] != 0), 1);
    clear_irq(1);

    // Resolve the parked miss (page-in + PRI answer).
    add_iommu_mapping(52'h00500, 52'h000F0, 20'h0, 1'b0, 1'b1, 1'b1);
    answer_pri(4'h0);
    wait_irq_t(0, 400000);
    check_ram(0, 64'h0005_0000, 512, 8'h70, "HUM miss resumed data");
    clear_irq(0);

    // HUM disabled: a fresh miss must block the sibling.
    ats_delay_vpn    = 52'h00600;
    ats_delay_cycles = 200;
    apb_write(20'h9348, 32'h0); // HUM off
    apb_read(20'h934C, rdata); stall0 = rdata[15:0];
    start_h2c_sz(0, 32'h0060_0000, 32'h000A_0000, 32'd512); // miss (delayed)
    repeat (20) @(posedge core_clk);
    t0 = cyc;
    start_h2c_sz(1, 32'h0040_0000, 32'h0006_0200, 32'd512); // ATC hit sibling
    wait_irq_t(1, 400000);
    dt = cyc - t0;
    $display("  [INFO] no-HUM sibling completed in %0d core cycles", dt);
    check_val("no-HUM sibling waits for miss", (dt > 120), 1);
    apb_read(20'h934C, rdata);
    check_val("SVM stall counted", (rdata[15:0] > stall0), 1);
    clear_irq(1);
    add_iommu_mapping(52'h00600, 52'h00100, 20'h0, 1'b0, 1'b1, 1'b1);
    answer_pri(4'h0);
    wait_irq_t(0, 400000);
    check_ram(0, 64'h000A_0000, 512, 8'h50, "no-HUM miss resumed data");
    clear_irq(0);
    apb_write(20'h9348, 32'h1); // HUM on again
    ats_delay_vpn    = 52'hFFFF_FFFF;
    ats_delay_cycles = 0;

    // --------------------------------------------------------------------
    // Test 5: sustained ATC-hit throughput
    // --------------------------------------------------------------------
    $display("\n--- Test 5: Sustained ATC-Hit Throughput ---");
    add_iommu_mapping(52'h00700, 52'h00110, 20'h0, 1'b0, 1'b1, 1'b1);
    add_iommu_mapping(52'h00701, 52'h00111, 20'h0, 1'b0, 1'b1, 1'b1);
    fill_host(32'h0011_0000, 8192, 8'h90);
    // Prefill translation for the page, then measure the transfer.
    start_h2c_sz(0, 32'h0070_0000, 32'h0009_0000, 32'd512);
    wait_irq(0);
    clear_irq(0);
    b0 = cpl_slots;
    t0 = cyc;
    win_reset = 1'b1;
    repeat (2) @(posedge core_clk);
    win_reset = 1'b0;
    start_h2c_sz(0, 32'h0070_0000, 32'h0008_0000, 32'd8192);
    wait_irq_t(0, 800000);
    dt    = cyc - last_doorbell_cyc;
    bytes = (cpl_slots - b0) * TLP_BYTES;
    check_ram(0, 64'h0008_0000, 8192, 8'h90, "throughput data");
    $display("  [INFO] end-to-end: %0d bytes in %0d cycles = %0d GB/s (slots=%0d)",
             bytes, dt, (bytes / (dt * 2)), cpl_slots - b0);
    dt = win_last - win_first + 1;
    $display("  [INFO] link window: %0d bytes in %0d cycles = %0d GB/s",
             bytes, dt, (bytes / (dt * 2)));
    // 31.5 GB/s at 500 MHz (2 ns/cycle) => 28.35 GB/s for the 90% exit criterion.
    check_val("link sustained >= 90% x16", ((bytes * 1000) / (dt * 2) >= 28350), 1);
    clear_irq(0);

    // --------------------------------------------------------------------
    // Test 6: wide stream-out beats
    // --------------------------------------------------------------------
    $display("\n--- Test 6: Wide Stream-Out Beats ---");
    apb_write(20'h9010, 32'hBEEF_0001);   // RD ch0 stream mode, TUSER seed
    add_iommu_mapping(52'h00800, 52'h00120, 20'h0, 1'b0, 1'b1, 1'b1);
    fill_host(32'h0012_0000, 512, 8'hA0);
    b0 = st_count[0];
    t0 = mm_act[0];
    start_h2c_sz(0, 32'h0080_0000, 32'h000B_0000, 32'd512);
    wait_irq(0);
    check_val("stream beats (512B / BEAT)", st_count[0] - b0, 512 / BEAT_BYTES);
    check_val("stream beat0 byte 0", st_rec[0][0].tdata[7:0], 8'hA0);
    check_val("stream beat0 byte 127", st_rec[0][0].tdata[1023:1016], 8'h1F);
    check_val("stream TLAST on last beat", st_rec[0][st_count[0]-1].tlast, 1);
    check_val("stream full TKEEP", (st_rec[0][0].tkeep === '1), 1'b1);
    check_val("stream TUSER seed", st_rec[0][0].tuser[15:0], 16'hBEEF);
    check_val("stream AXI-MM idle", mm_act[0] - t0, 0);
    apb_write(20'h9010, 32'h0000_0000);
    clear_irq(0);

    // --------------------------------------------------------------------
    // Test 7: end-to-end line rate
    // --------------------------------------------------------------------
    $display("\n--- Test 7: End-to-End Line Rate ---");
    add_iommu_mapping(52'h00900, 52'h00130, 20'h0, 1'b0, 1'b1, 1'b1);
    add_iommu_mapping(52'h00901, 52'h00131, 20'h0, 1'b0, 1'b1, 1'b1);
    fill_host(32'h0013_0000, 8192, 8'hD0);
    start_h2c_sz(0, 32'h0090_0000, 32'h000C_0000, 32'd512); // prefill ATC
    wait_irq(0);
    clear_irq(0);
    start_h2c_sz(0, 32'h0090_0000, 32'h000D_0000, 32'd8192);
    wait_irq_t(0, 800000);
    dt = cyc - last_doorbell_cyc;
    check_ram(0, 64'h000D_0000, 8192, 8'hD0, "end-to-end data");
    $display("  [INFO] end-to-end: 8192 bytes in %0d cycles = %0d GB/s", dt, (8192 / (dt * 2)));
    check_val("end-to-end >= 90% x16", ((8192 * 1000) / (dt * 2) >= 28350), 1);
    clear_irq(0);

    // ====================================================================
    // Final Summary
    // ====================================================================
    $display("\n=======================================================");
    if (errors == 0) begin
      $display(" [tb_m8] ALL TESTS PASSED (0 errors)");
    end else begin
      $display(" [tb_m8] FAILED: %0d error(s) encountered", errors);
    end
    $display("=======================================================\n");

    repeat (10) @(posedge csr_clk);
    $finish;
  end

  // Watchdog timeout
  initial begin
    #2000000;
    $display("\n[tb_m8] ERROR: Watchdog timeout reached!");
    $finish;
  end

endmodule
