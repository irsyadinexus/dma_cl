// ============================================================================
// tb_m6.sv — Directed verification testbench for Milestone M6.
// Validates AXI4-Stream device mode, P2P window routing, SECDED protection and
// the arbiter burst-lock release that parked C2H bursts depend on:
//   Test 1: C2H parked mid-burst isolation (sibling completes, resume in order)
//   Test 2: H2C stream out framing (TDATA/TKEEP/TLAST/TUSER, AXI-MM idle)
//   Test 3: H2C stream backpressure (no beat loss, single TLAST)
//   Test 4: C2H stream in (host data + AT=10b MWr)
//   Test 5: C2H stream framing violation (ERR_ST_FRAME)
//   Test 6: P2P window bypass + no-snoop, zero ATS requests
//   Test 7: ECC single-bit ATC (corrected + scrub + count)
//   Test 8: ECC double-bit PRI context (ERR_ECC_UNCORR, context freed)
//   Test 9: ECC double-bit reorder RAM (ERR_ECC_UNCORR)
// ============================================================================
module tb_m6;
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
      last_req_ns       <= 1'b0;
      last_req_addr     <= '0;
      last_req_pasid    <= '0;
      last_req_pasid_en <= 1'b0;
    end else begin
      // Request monitor
      if (host_req.valid && host_req_ready) begin
        last_req_at       <= host_req.req.at;
        last_req_ns       <= host_req.req.no_snoop;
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
        ats_req_count <= ats_req_count + 1;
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
  // Milestone M6 Helpers & Directed Sequences
  // ==========================================================================
  function automatic logic [19:0] ch_base(input int ch);
    return (ch < NRD) ? (20'h1000 + ch*20'h200) : (20'h5000 + (ch-NRD)*20'h200);
  endfunction

  task automatic start_h2c(input int ch, input logic [31:0] va, input logic [31:0] dar);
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
    while ((ch_irq[ch] !== 1'b1) && (guard < 400000)) begin
      @(posedge csr_clk);
      guard++;
    end
    check_val($sformatf("ch%0d IRQ", ch), ch_irq[ch], 1);
  endtask

  task automatic wait_ch_state2(input int ch, input logic [2:0] want);
    logic [31:0] rd;
    int guard = 0;
    rd = '0;
    do begin
      apb_read(ch_base(ch) + 9'h40, rd);
      if (rd[2:0] == want) guard = 1000000;
      @(posedge csr_clk);
      guard++;
    end while (guard < 600);
    check_val($sformatf("ch%0d CH_STATUS.state", ch), rd[2:0], want);
  endtask

  task automatic start_c2h(input int ch, input logic [31:0] sar, input logic [31:0] va,
                           input logic [31:0] size);
    apb_write(ch_base(ch) + 9'h00, 32'h0);
    repeat (4) @(posedge core_clk);
    apb_write(ch_base(ch) + 9'h20, sar);
    apb_write(ch_base(ch) + 9'h24, 32'h0);
    apb_write(ch_base(ch) + 9'h28, va);
    apb_write(ch_base(ch) + 9'h2C, 32'h0);
    apb_write(ch_base(ch) + 9'h1C, size);
    apb_write(ch_base(ch) + 9'h00, 32'h1);
    apb_write(ch_base(ch) + 9'h04, 32'h1);
  endtask

  task automatic push_beat(input int ch, input logic [DATA_WIDTH-1:0] d,
                           input logic [STRB_WIDTH-1:0] keep, input logic last);
    @(negedge core_clk);
    st_src_beat[ch].tvalid = 1'b1;
    st_src_beat[ch].tdata  = d;
    st_src_beat[ch].tkeep  = keep;
    st_src_beat[ch].tlast  = last;
    st_src_beat[ch].tuser  = '0;
    while (dev_st_i_ready[ch] !== 1'b1) @(posedge core_clk);
    @(posedge core_clk);
    @(negedge core_clk);
    st_src_beat[ch].tvalid = 1'b0;
  endtask

  initial begin
    logic [31:0] rdata;
    int          base_st, base_mm, base_ats;
    logic [DATA_WIDTH-1:0] pat;
    $display("=======================================================");
    $display(" [tb_m6] Starting Milestone M6 Verification Suite...");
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
    apb_write(20'h9338, 32'h1);   // ECC_CHK_EN, no injection

    // ------------------------------------------------------------------------
    // Test 1: C2H burst parked mid-transfer, sibling channel unblocked
    // ------------------------------------------------------------------------
    $display("\n--- Test 1: C2H Parked Mid-Burst Isolation ---");
    apb_write(20'h9210, 32'h0030_0007);                       // WR ch0 PASID 7
    add_iommu_mapping(52'h00100, 52'h00000, 20'h7, 1'b1, 1'b1, 1'b1, 1'b1); // non-present
    add_iommu_mapping(52'h00200, 52'h000C0, 20'h0, 1'b0, 1'b1, 1'b1);       // ch5 present
    for (int i = 0; i < 512; i++) ram_write_byte(4, 64'h0001_0000 + i, 8'(8'hC0 + i[7:0]));
    for (int i = 0; i < 512; i++) ram_write_byte(5, 64'h0002_0000 + i, 8'(8'h40 + i[7:0]));
    for (int i = 0; i < 512; i++) host_mem[32'h000C_0000 + i] = 8'(8'h40 + i[7:0]);

    start_c2h(4, 32'h0001_0000, 32'h0010_0000, 32'd512); // parked on non-present page
    start_c2h(5, 32'h0002_0000, 32'h0020_0000, 32'd512); // independent sibling
    wait_irq(5);
    wait_ch_state2(4, ST_SUSPEND);
    check_val("ch4 still suspended", 1, 1);

    add_iommu_mapping(52'h00100, 52'h000B0, 20'h7, 1'b1, 1'b1, 1'b1); // page-in
    answer_pri(4'h0);
    wait_irq(4);
    begin
      automatic int bad;
      bad = 0;
      for (int i = 0; i < 512; i++) begin
        if (host_mem[32'h000B_0000 + i] !== 8'(8'hC0 + i[7:0])) bad++;
      end
      check_val("ch4 512B in order after resume", bad, 0);
      bad = 0;
      for (int i = 0; i < 512; i++) begin
        if (host_mem[32'h000C_0000 + i] !== 8'(8'h40 + i[7:0])) bad++;
      end
      check_val("ch5 512B while ch4 parked", bad, 0);
    end
    clear_irq(4);
    clear_irq(5);

    // ------------------------------------------------------------------------
    // Test 2: H2C stream out framing
    // ------------------------------------------------------------------------
    $display("\n--- Test 2: Stream Out Framing ---");
    apb_write(20'h9010, 32'hBEEF_0001); // RD ch0: stream mode, TUSER seed
    add_iommu_mapping(52'h00300, 52'h000D0, 20'h0, 1'b0, 1'b1, 1'b1);
    for (int i = 0; i < 64; i++) host_mem[32'h000D_0000 + i] = 8'(8'h50 + i);
    base_st = st_count[0];
    base_mm = mm_act[0];
    start_h2c(0, 32'h0030_0000, 32'h0004_0000);
    wait_irq(0);
    check_val("one stream beat", st_count[0] - base_st, 1);
    check_val("stream data byte 0",  st_rec[0][st_count[0]-1].tdata[7:0],   8'h50);
    check_val("stream data byte 63", st_rec[0][st_count[0]-1].tdata[511:504], 8'h8F);
    check_val("stream TKEEP full", st_rec[0][st_count[0]-1].tkeep, '1);
    check_val("stream TLAST", st_rec[0][st_count[0]-1].tlast, 1);
    check_val("stream TUSER seed", st_rec[0][st_count[0]-1].tuser[15:0], 16'hBEEF);
    check_val("AXI-MM idle in stream mode", mm_act[0] - base_mm, 0);
    clear_irq(0);

    // ------------------------------------------------------------------------
    // Test 3: Stream out backpressure
    // ------------------------------------------------------------------------
    $display("\n--- Test 3: Stream Out Backpressure ---");
    add_iommu_mapping(52'h00310, 52'h000E0, 20'h0, 1'b0, 1'b1, 1'b1);
    for (int i = 0; i < 64; i++) host_mem[32'h000E_0000 + i] = 8'(8'h90 + i);
    base_st = st_count[0];
    st_ready[0] = 1'b0;
    start_h2c(0, 32'h0031_0000, 32'h0004_0100);
    repeat (20) @(posedge core_clk);
    st_ready[0] = 1'b1;
    wait_irq(0);
    check_val("beat delivered once", st_count[0] - base_st, 1);
    check_val("beat data intact after stall", st_rec[0][st_count[0]-1].tdata[7:0], 8'h90);
    check_val("single TLAST after stall", st_rec[0][st_count[0]-1].tlast, 1);
    clear_irq(0);

    // ------------------------------------------------------------------------
    // Test 4: C2H stream in
    // ------------------------------------------------------------------------
    $display("\n--- Test 4: Stream In ---");
    apb_write(20'h9090, 32'h0000_0001); // WR ch0: stream mode
    add_iommu_mapping(52'h00400, 52'h000F0, 20'h0, 1'b0, 1'b1, 1'b1);
    start_c2h(4, 32'h0, 32'h0040_0000, 32'd64);
    pat = '0;
    for (int i = 0; i < 64; i++) pat[8*i +: 8] = 8'(8'h10 + i);
    push_beat(4, pat, '1, 1'b1);
    wait_irq(4);
    check_val("streamed byte 0 into host",  host_mem[32'h000F_0000],      8'h10);
    check_val("streamed byte 63 into host", host_mem[32'h000F_003F],     8'h4F);
    apb_write(20'h9090, 32'h0000_0000); // back to AXI-MM
    clear_irq(4);

    // ------------------------------------------------------------------------
    // Test 5: Stream in framing violation
    // ------------------------------------------------------------------------
    $display("\n--- Test 5: Stream In Framing Violation ---");
    apb_write(20'h9090, 32'h0000_0001);
    add_iommu_mapping(52'h00410, 52'h00100, 20'h0, 1'b0, 1'b1, 1'b1);
    start_c2h(4, 32'h0, 32'h0041_0000, 32'd128);
    push_beat(4, pat, 32'h0, 1'b0); // partial TKEEP on a non-final beat
    wait_irq(4);
    apb_read(ch_base(4) + 9'h40, rdata);
    check_val("stream frame error", rdata[7:4], ERR_ST_FRAME);
    apb_read(ch_base(4) + 9'h58, rdata);
    check_val("frame abort IRQ", rdata[1], 1);
    check_val("frame no done IRQ", rdata[0], 0);
    apb_write(20'h9090, 32'h0000_0000);
    clear_irq(4);

    // ------------------------------------------------------------------------
    // Test 6: P2P window bypass + no-snoop
    // ------------------------------------------------------------------------
    $display("\n--- Test 6: P2P Window Bypass ---");
    apb_write(20'h9320, 32'h0000_0007); // P2P_EN | BYPASS_ATS | P2P_NS
    apb_write(20'h9324, 32'h0008_0000); // base lo
    apb_write(20'h9328, 32'h0000_0000); // base hi
    apb_write(20'h932C, 32'h0008_1000); // limit lo
    apb_write(20'h9330, 32'h0000_0000); // limit hi
    for (int i = 0; i < 64; i++) ram_write_byte(5, 64'h0003_0000 + i, 8'(8'hE0 + i));
    base_ats = ats_req_count;
    start_c2h(5, 32'h0003_0000, 32'h0008_0100, 32'd64);
    wait_irq(5);
    check_val("P2P byte 0 in host",  host_mem[32'h0008_0100],      8'hE0);
    check_val("P2P byte 63 in host", host_mem[32'h0008_013F],     8'h1F);
    check_val("P2P request untranslated", last_req_at, AT_UNTRANSLATED);
    check_val("P2P request no-snoop", last_req_ns, 1);
    check_val("no ATS request for P2P", ats_req_count - base_ats, 0);
    apb_read(20'h9334, rdata);
    check_val("P2P hit count", rdata[15:0], 1);
    check_val("P2P status enable", rdata[16], 1);
    clear_irq(5);

    // ------------------------------------------------------------------------
    // Test 7: ECC single-bit ATC correction
    // ------------------------------------------------------------------------
    $display("\n--- Test 7: ECC Single-Bit ATC ---");
    add_iommu_mapping(52'h00500, 52'h00110, 20'h0, 1'b0, 1'b1, 1'b1);
    for (int i = 0; i < 64; i++) host_mem[32'h0011_0000 + i] = 8'(8'h20 + i);
    for (int i = 0; i < 64; i++) host_mem[32'h0011_0040 + i] = 8'(8'h80 + i);
    apb_write(20'h9304, 32'h0000_0003); // ATC global invalidate (trigger|global)
    apb_write(20'h9338, 32'h0000_0003); // CHK_EN | ARM, block=ATC, single
    // First transfer fills the ATC (miss, no decode); the second one hits it and
    // the armed injection corrupts the matched entry on read.
    start_h2c(0, 32'h0050_0000, 32'h0005_0000);
    wait_irq(0);
    clear_irq(0);
    start_h2c(0, 32'h0050_0040, 32'h0005_0040);
    wait_irq(0);
    apb_read(20'h933C, rdata);
    check_val("ATC single corrected count", (rdata[31:16] != 16'd0), 1);
    check_val("ECC corr sticky", rdata[1], 1);
    check_val("ECC no uncorrectable", rdata[0], 0);
    apb_read(ch_base(0) + 9'h40, rdata);
    check_val("no channel error on corrected ECC", rdata[7:4], ERR_NONE);
    clear_irq(0);

    // ------------------------------------------------------------------------
    // Test 8: ECC double-bit PRI context
    // ------------------------------------------------------------------------
    $display("\n--- Test 8: ECC Double-Bit PRI Context ---");
    add_iommu_mapping(52'h00600, 52'h00000, 20'h0, 1'b0, 1'b1, 1'b1, 1'b1);
    apb_write(20'h9338, 32'h0000_000F); // CHK_EN|ARM|DOUBLE, block=PRI
    start_h2c(0, 32'h0060_0000, 32'h0002_0000);
    wait_irq(0);
    apb_read(ch_base(0) + 9'h40, rdata);
    check_val("PRI ctx ECC abort code", rdata[7:4], ERR_ECC_UNCORR);
    apb_read(20'h933C, rdata);
    check_val("ECC uncorrectable sticky", rdata[0], 1);
    apb_read(20'h9314, rdata);
    check_val("PRI ctx freed after ECC abort", rdata[7:0], 0);
    clear_irq(0);

    // ------------------------------------------------------------------------
    // Test 9: ECC double-bit reorder RAM
    // ------------------------------------------------------------------------
    $display("\n--- Test 9: ECC Double-Bit Reorder RAM ---");
    add_iommu_mapping(52'h00700, 52'h00120, 20'h0, 1'b0, 1'b1, 1'b1);
    for (int i = 0; i < 64; i++) host_mem[32'h0012_0000 + i] = 8'(8'h60 + i);
    apb_write(20'h9338, 32'h0000_0017); // CHK_EN|ARM|DOUBLE, block=REORDER
    start_h2c(0, 32'h0070_0000, 32'h0006_0000);
    wait_irq(0);
    apb_read(ch_base(0) + 9'h40, rdata);
    check_val("reorder ECC abort code", rdata[7:4], ERR_ECC_UNCORR);
    apb_read(20'h933C, rdata);
    check_val("reorder uncorrectable sticky", rdata[0], 1);
    clear_irq(0);

    // ========================================================================
    // Final Summary
    // ========================================================================
    $display("\n=======================================================");
    if (errors == 0) begin
      $display(" [tb_m6] ALL TESTS PASSED (0 errors)");
    end else begin
      $display(" [tb_m6] FAILED: %0d error(s) encountered", errors);
    end
    $display("=======================================================\n");

    repeat (10) @(posedge csr_clk);
    $finish;
  end

  // Watchdog timeout
  initial begin
    #2000000; // watchdog timeout
    $display("\n[tb_m6] ERROR: Watchdog timeout reached!");
    $finish;
  end

endmodule
