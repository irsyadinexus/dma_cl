// ============================================================================
// tb_m5.sv — Directed verification testbench for Milestone M5.
// Validates PRI page-fault suspend/resume and per-channel fault isolation:
//   Test 1: PRI disabled fallback (non_present -> ERR_ATS_FAIL, no Page Request)
//   Test 2: PRI fault & resume (ST_SUSPEND, PRG success, retry, data correct)
//   Test 3: Channel isolation (sibling channel completes while ch0 parked)
//   Test 4: Concurrent faults (two live contexts, both resumed)
//   Test 5: PRG failure (abort with ERR_PRI_FAIL)
//   Test 6: PRG timeout (abort with ERR_PRI_TIMEOUT)
//   Test 7: PRI_STATUS counters (PRGs issued, last code, active contexts)
// ============================================================================
module tb_m5;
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
      assign dev_st_o_ready[k] = 1'b1;
      assign dev_st_i[k]       = '0;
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
  // Host PCIe BFM (Requests & Completions)
  // ==========================================================================
  assign host_req_ready = 1'b1;

  logic [63:0]       cpl_addr;
  logic [TAG_W-1:0]  cpl_tag;
  logic [12:0]       cpl_byte_count;
  logic [7:0]        cpl_beats_rem;
  logic              cpl_active;

  always_ff @(posedge core_clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
      host_cpl          <= '0;
      cpl_addr          <= '0;
      cpl_tag           <= '0;
      cpl_byte_count    <= '0;
      cpl_beats_rem     <= '0;
      cpl_active        <= 1'b0;
      last_req_at       <= AT_UNTRANSLATED;
      last_req_addr     <= '0;
      last_req_pasid    <= '0;
      last_req_pasid_en <= 1'b0;
    end else begin
      // Request monitor
      if (host_req.valid && host_req_ready) begin
        last_req_at       <= host_req.req.at;
        last_req_addr     <= host_req.req.addr;
        last_req_pasid    <= host_req.req.pasid;
        last_req_pasid_en <= host_req.req.pasid_en;

        // Write sink
        if (!host_req.req.is_read) begin
          for (int i = 0; i < 64; i++) begin
            automatic int unsigned off = (int'(host_req.req.addr) + i) % HOST_MEM_SIZE;
            host_mem[off] <= host_req.wdata[8*i +: 8];
          end
        end
      end

      // Read completion generator
      if (!cpl_active) begin
        if (host_req.valid && host_req_ready && host_req.req.is_read) begin
          automatic logic [7:0] total_beats;
          total_beats = 8'((host_req.req.len_bytes + 13'd63) >> 6);
          cpl_active     <= 1'b1;
          cpl_addr       <= host_req.req.addr + 64;
          cpl_tag        <= host_req.req.tag;
          cpl_byte_count <= host_req.req.len_bytes;
          cpl_beats_rem  <= total_beats - 1'b1;

          host_cpl.valid           <= 1'b1;
          host_cpl.meta.tag        <= host_req.req.tag;
          host_cpl.meta.byte_count <= host_req.req.len_bytes;
          host_cpl.meta.lower_addr <= host_req.req.addr[6:0];
          host_cpl.meta.status     <= CPL_SC;
          host_cpl.meta.last       <= (total_beats <= 8'd1);
          for (int i = 0; i < 64; i++) begin
            automatic int unsigned off = (int'(host_req.req.addr) + i) % HOST_MEM_SIZE;
            host_cpl.rdata[8*i +: 8] <= host_mem[off];
          end
        end else begin
          host_cpl.valid <= 1'b0;
        end
      end else begin
        if (host_cpl.valid && host_cpl_ready) begin
          if (cpl_beats_rem == 0) begin
            cpl_active     <= 1'b0;
            host_cpl.valid <= 1'b0;
          end else begin
            cpl_beats_rem  <= cpl_beats_rem - 1'b1;
            cpl_addr       <= cpl_addr + 64;

            host_cpl.valid           <= 1'b1;
            host_cpl.meta.tag        <= cpl_tag;
            host_cpl.meta.byte_count <= cpl_byte_count;
            host_cpl.meta.lower_addr <= cpl_addr[6:0];
            host_cpl.meta.status     <= CPL_SC;
            host_cpl.meta.last       <= (cpl_beats_rem == 8'd1);
            for (int i = 0; i < 64; i++) begin
              automatic int unsigned off = (int'(cpl_addr) + i) % HOST_MEM_SIZE;
              host_cpl.rdata[8*i +: 8] <= host_mem[off];
            end
          end
        end
      end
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

  // ATS Translation Handler
  always_ff @(posedge core_clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
      ats_dn.ats_req_ready <= 1'b1;
      ats_dn.ats_rsp_valid <= 1'b0;
      ats_dn.ats_rsp_id    <= '0;
      ats_dn.ats_rsp       <= '0;
      ats_dn.pri_req_ready <= 1'b1;
      ats_dn.inval_valid   <= 1'b0;
      ats_dn.inval_pasid   <= '0;
      ats_dn.inval_pasid_en<= 1'b0;
      ats_dn.inval_global  <= 1'b0;
      ats_dn.inval_addr    <= '0;
    end else begin
      ats_dn.ats_req_ready <= 1'b1;
      ats_dn.ats_rsp_valid <= 1'b0;

      if (ats_up.ats_req_valid && ats_dn.ats_req_ready) begin
        automatic int match_idx = -1;
        automatic logic [51:0] req_vpn;
        req_vpn = ats_up.ats_req_addr[63:12];

        for (int i = iommu_pt.size() - 1; i >= 0; i--) begin
          if (iommu_pt[i].valid && (iommu_pt[i].vpn == req_vpn) &&
              (!iommu_pt[i].pasid_en || (iommu_pt[i].pasid == ats_up.ats_req_pasid))) begin
            match_idx = i;
            break;
          end
        end

        ats_dn.ats_rsp_valid <= 1'b1;
        ats_dn.ats_rsp_id    <= ats_up.ats_req_id;

        if (match_idx >= 0) begin
          ats_dn.ats_rsp.trans_addr  <= {iommu_pt[match_idx].ppn, 12'b0};
          ats_dn.ats_rsp.size        <= 64'h1000;
          ats_dn.ats_rsp.r           <= iommu_pt[match_idx].r_perm;
          ats_dn.ats_rsp.w           <= iommu_pt[match_idx].w_perm;
          ats_dn.ats_rsp.priv        <= iommu_pt[match_idx].priv;
          ats_dn.ats_rsp.non_present <= iommu_pt[match_idx].non_present;
          ats_dn.ats_rsp.fail        <= iommu_pt[match_idx].fail;
        end else begin
          ats_dn.ats_rsp.trans_addr  <= '0;
          ats_dn.ats_rsp.size        <= 64'h1000;
          ats_dn.ats_rsp.r           <= 1'b0;
          ats_dn.ats_rsp.w           <= 1'b0;
          ats_dn.ats_rsp.priv        <= 1'b0;
          ats_dn.ats_rsp.non_present <= 1'b0;
          ats_dn.ats_rsp.fail        <= 1'b1;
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
    if (ch < NRD) apb_write(20'h1000 + ch*20'h200 + 9'h54, 32'h7);
    else          apb_write(20'h5000 + (ch-NRD)*20'h200 + 9'h54, 32'h7);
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
  // Milestone M5 Test Helpers & Directed Sequences
  // ==========================================================================
  task automatic start_h2c(input int ch, input logic [31:0] va, input logic [31:0] dar);
    // Disable first so dma_top clears the per-channel sticky error, then re-arm.
    apb_write(rd_ch(ch) + 9'h00, 32'h0);
    repeat (4) @(posedge core_clk);
    apb_write(rd_ch(ch) + 9'h20, va);
    apb_write(rd_ch(ch) + 9'h24, 32'h0);
    apb_write(rd_ch(ch) + 9'h28, dar);
    apb_write(rd_ch(ch) + 9'h2C, 32'h0);
    apb_write(rd_ch(ch) + 9'h1C, 32'd64);
    apb_write(rd_ch(ch) + 9'h00, 32'h1);
    apb_write(rd_ch(ch) + 9'h04, 32'h1);
  endtask

  task automatic wait_irq(input int ch);
    int guard = 0;
    while ((ch_irq[ch] !== 1'b1) && (guard < 200000)) begin
      @(posedge csr_clk);
      guard++;
    end
    check_val($sformatf("ch%0d IRQ", ch), ch_irq[ch], 1);
  endtask

  task automatic wait_ch_state(input int ch, input logic [2:0] want);
    logic [31:0] rd;
    int guard = 0;
    rd = '0;
    do begin
      apb_read(rd_ch(ch) + 9'h40, rd);
      if (rd[2:0] == want) guard = 1000000;
      @(posedge csr_clk);
      guard++;
    end while (guard < 400);
    check_val($sformatf("ch%0d CH_STATUS.state", ch), rd[2:0], want);
  endtask

  task automatic wait_ctx_count(input int n);
    logic [31:0] rd;
    int guard = 0;
    rd = '0;
    do begin
      apb_read(20'h9314, rd);
      if (rd[7:0] == 8'(n)) guard = 1000000;
      @(posedge csr_clk);
      guard++;
    end while (guard < 400);
    check_val($sformatf("PRI_STATUS active contexts == %0d", n), rd[7:0], 8'(n));
  endtask

  initial begin
    logic [31:0] rdata;
    $display("=======================================================");
    $display(" [tb_m5] Starting Milestone M5 Verification Suite...");
    $display("=======================================================");

    // Reset sequence
    core_rst_n = 0; axi_rst_n = 0; csr_rst_n = 0;
    s_apb_psel = 0; s_apb_penable = 0; s_apb_pwrite = 0;
    repeat (10) @(posedge csr_clk);
    core_rst_n = 1; axi_rst_n = 1; csr_rst_n = 1;
    repeat (5) @(posedge csr_clk);

    // Global engines enable + ATS on
    apb_write(20'h0008, 32'h1); // RD_ENGINE_EN
    apb_write(20'h000C, 32'h1); // WR_ENGINE_EN
    apb_write(20'h9300, 32'h1); // E_ATS_CTRL: ATS_EN = 1

    // ------------------------------------------------------------------------
    // Test 1: PRI disabled fallback
    // ------------------------------------------------------------------------
    $display("\n--- Test 1: PRI Disabled Fallback ---");
    apb_write(20'h9310, 32'h0); // PRI_CTRL: PRI_EN = 0
    add_iommu_mapping(52'h000F0, 52'h00040, 20'h0, 1'b0, 1'b1, 1'b1, 1'b1);

    start_h2c(0, 32'h000F_0000, 32'h0002_0000);
    wait_irq(0);
    apb_read(rd_ch(0) + 9'h40, rdata); // CH_STATUS
    check_val("Fallback error is ERR_ATS_FAIL", rdata[7:4], ERR_ATS_FAIL);
    check_val("No page request issued", pri_req_count, 0);
    clear_irq(0);

    // ------------------------------------------------------------------------
    // Test 2: PRI fault & resume
    // ------------------------------------------------------------------------
    $display("\n--- Test 2: PRI Fault & Resume ---");
    apb_write(20'h9310, 32'h1); // PRI_EN = 1
    add_iommu_mapping(52'h00100, 52'h00000, 20'h0, 1'b0, 1'b1, 1'b1, 1'b1);

    start_h2c(0, 32'h0010_0000, 32'h0003_0000);
    wait_ch_state(0, ST_SUSPEND);
    apb_read(20'h9314, rdata); // E_PRI_STATUS
    check_val("One active fault context", rdata[7:0], 1);

    // Host page-in: populate the new PA and make the mapping present.
    for (int i = 0; i < 64; i++) host_mem[32'h000B_0000 + i] = 8'(8'h50 + i);
    add_iommu_mapping(52'h00100, 52'h000B0, 20'h0, 1'b0, 1'b1, 1'b1);
    answer_pri(4'h0);

    wait_irq(0);
    check_val("Resumed data byte 0",  ram_read_byte(0, 64'h0003_0000), 8'h50);
    check_val("Resumed data byte 63", ram_read_byte(0, 64'h0003_003F), 8'h8F);
    apb_read(20'h9314, rdata);
    check_val("Context freed after resume", rdata[7:0], 0);
    clear_irq(0);

    // ------------------------------------------------------------------------
    // Test 3: Channel isolation
    // ------------------------------------------------------------------------
    $display("\n--- Test 3: Channel Isolation ---");
    add_iommu_mapping(52'h00110, 52'h00010, 20'h0, 1'b0, 1'b1, 1'b1, 1'b1); // ch0: non-present
    add_iommu_mapping(52'h00140, 52'h000C0, 20'h0, 1'b0, 1'b1, 1'b1);       // ch1: present
    for (int i = 0; i < 64; i++) host_mem[32'h000C_0000 + i] = 8'(8'hE0 + i);

    start_h2c(0, 32'h0011_0000, 32'h0006_0000);
    start_h2c(1, 32'h0014_0000, 32'h0007_0000);

    wait_irq(1);
    apb_read(rd_ch(0) + 9'h40, rdata);
    check_val("ch0 still suspended while ch1 completes", rdata[2:0], ST_SUSPEND);
    apb_read(20'h9314, rdata);
    check_val("One active context", rdata[7:0], 1);

    for (int i = 0; i < 64; i++) host_mem[32'h000A_0000 + i] = 8'(8'h90 + i);
    add_iommu_mapping(52'h00110, 52'h000A0, 20'h0, 1'b0, 1'b1, 1'b1);
    answer_pri(4'h0);

    wait_irq(0);
    check_val("ch0 resumed data byte 0",  ram_read_byte(0, 64'h0006_0000), 8'h90);
    check_val("ch1 data byte 0",         ram_read_byte(1, 64'h0007_0000), 8'hE0);
    check_val("ch1 data byte 63",        ram_read_byte(1, 64'h0007_003F), 8'h1F);
    clear_irq(0);
    clear_irq(1);

    // ------------------------------------------------------------------------
    // Test 4: Concurrent faults
    // ------------------------------------------------------------------------
    $display("\n--- Test 4: Concurrent Faults ---");
    add_iommu_mapping(52'h00120, 52'h00000, 20'h0, 1'b0, 1'b1, 1'b1, 1'b1);
    add_iommu_mapping(52'h00130, 52'h00000, 20'h0, 1'b0, 1'b1, 1'b1, 1'b1);

    start_h2c(0, 32'h0012_0000, 32'h0008_0000);
    start_h2c(1, 32'h0013_0000, 32'h0009_0000);

    wait_ctx_count(2);

    // Page in both pages before answering, so service order does not matter.
    for (int i = 0; i < 64; i++) begin
      host_mem[32'h000D_0000 + i] = 8'(8'h30 + i);
      host_mem[32'h000E_0000 + i] = 8'(8'h70 + i);
    end
    add_iommu_mapping(52'h00120, 52'h000D0, 20'h0, 1'b0, 1'b1, 1'b1);
    add_iommu_mapping(52'h00130, 52'h000E0, 20'h0, 1'b0, 1'b1, 1'b1);

    answer_pri(4'h0); // first context
    answer_pri(4'h0); // second context (queued after the first resumes)

    wait_irq(0);
    wait_irq(1);
    check_val("ch0 concurrent-fault data byte 0",  ram_read_byte(0, 64'h0008_0000), 8'h30);
    check_val("ch1 concurrent-fault data byte 0",  ram_read_byte(1, 64'h0009_0000), 8'h70);
    apb_read(20'h9314, rdata);
    check_val("All contexts freed", rdata[7:0], 0);
    clear_irq(0);
    clear_irq(1);

    // ------------------------------------------------------------------------
    // Test 5: PRG failure
    // ------------------------------------------------------------------------
    $display("\n--- Test 5: PRG Failure ---");
    add_iommu_mapping(52'h00150, 52'h00000, 20'h0, 1'b0, 1'b1, 1'b1, 1'b1);
    start_h2c(0, 32'h0015_0000, 32'h0002_0000);

    answer_pri(4'h1); // PRG denied
    wait_irq(0);
    apb_read(rd_ch(0) + 9'h40, rdata);
    check_val("PRG failure error is ERR_PRI_FAIL", rdata[7:4], ERR_PRI_FAIL);
    apb_read(rd_ch(0) + 9'h58, rdata); // C_INT_STATUS
    check_val("Abort IRQ asserted", rdata[1], 1);
    check_val("Done IRQ not asserted", rdata[0], 0);
    clear_irq(0);

    // ------------------------------------------------------------------------
    // Test 6: PRG timeout
    // ------------------------------------------------------------------------
    $display("\n--- Test 6: PRG Timeout ---");
    apb_write(20'h9310, 32'h0103); // PRI_EN=1, TIMEOUT_EN=1, TIMEOUT_CYCLES=1
    add_iommu_mapping(52'h00160, 52'h00000, 20'h0, 1'b0, 1'b1, 1'b1, 1'b1);
    start_h2c(0, 32'h0016_0000, 32'h0002_0000);

    wait_irq(0); // PRG withheld: watchdog aborts the context
    apb_read(rd_ch(0) + 9'h40, rdata);
    check_val("PRG timeout error is ERR_PRI_TIMEOUT", rdata[7:4], ERR_PRI_TIMEOUT);
    apb_read(20'h9314, rdata);
    check_val("Timed-out context freed", rdata[7:0], 0);
    clear_irq(0);
    apb_write(20'h9310, 32'h1); // TIMEOUT_EN=0

    // ------------------------------------------------------------------------
    // Test 7: Status counters
    // ------------------------------------------------------------------------
    $display("\n--- Test 7: Status Counters ---");
    apb_read(20'h9314, rdata);
    check_val("PRI_STATUS total page requests", rdata[31:16], pri_req_count);
    check_val("PRI_STATUS last PRG code", rdata[15:8], 4'h1);
    check_val("PRI_STATUS no active contexts", rdata[7:0], 0);

    // ========================================================================
    // Final Summary
    // ========================================================================
    $display("\n=======================================================");
    if (errors == 0) begin
      $display(" [tb_m5] ALL TESTS PASSED (0 errors)");
    end else begin
      $display(" [tb_m5] FAILED: %0d error(s) encountered", errors);
    end
    $display("=======================================================\n");

    repeat (10) @(posedge csr_clk);
    $finish;
  end

  // Watchdog timeout
  initial begin
    #2000000; // watchdog timeout
    $display("\n[tb_m5] ERROR: Watchdog timeout reached!");
    $finish;
  end

endmodule
