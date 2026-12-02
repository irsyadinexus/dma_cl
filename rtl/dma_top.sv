// ============================================================================
// dma_top.sv — IP-Agnostic PCIe Gen4 HDMA-native Scatter-Gather DMA Top Level.
// Synthesizable, vendor-independent core.
// ============================================================================
module dma_top (
  // ---- Clocks & Resets ----
  input  logic core_clk,       // DMA datapath clock (~500 MHz)
  input  logic core_rst_n,
  input  logic axi_clk,        // Device-side AXI clock
  input  logic axi_rst_n,
  input  logic csr_clk,        // Register access clock
  input  logic csr_rst_n,

  // ---- Host PCIe Transaction Requester (Master Out) ----
  output dma_pkg::pcie_req_bus_t host_req,
  input  logic                   host_req_ready,

  // ---- Host PCIe Transaction Completion (Slave In) ----
  input  dma_pkg::pcie_cpl_bus_t host_cpl,
  output logic                   host_cpl_ready,

  // ---- Host CSR APB Slave Interface (BAR0) ----
  input  logic [19:0]            s_apb_paddr,
  input  logic                   s_apb_psel,
  input  logic                   s_apb_penable,
  input  logic                   s_apb_pwrite,
  input  logic [31:0]            s_apb_pwdata,
  input  logic [3:0]             s_apb_pstrb,
  output logic [31:0]            s_apb_prdata,
  output logic                   s_apb_pready,
  output logic                   s_apb_pslverr,

  // ---- Device-side AXI4-MM, per channel ----
  output dma_pkg::axi_mm_m2s_t dev_mm_m2s     [dma_pkg::NUM_RD_CH + dma_pkg::NUM_WR_CH],
  input  dma_pkg::axi_mm_s2m_t dev_mm_s2m     [dma_pkg::NUM_RD_CH + dma_pkg::NUM_WR_CH],

  // ---- Device-side AXI4-Stream, per channel ----
  output dma_pkg::axis_data_t  dev_st_o       [dma_pkg::NUM_RD_CH + dma_pkg::NUM_WR_CH],
  input  logic                 dev_st_o_ready [dma_pkg::NUM_RD_CH + dma_pkg::NUM_WR_CH],
  input  dma_pkg::axis_data_t  dev_st_i       [dma_pkg::NUM_RD_CH + dma_pkg::NUM_WR_CH],
  output logic                 dev_st_i_ready [dma_pkg::NUM_RD_CH + dma_pkg::NUM_WR_CH],

  // ---- Interrupts & MSI Configuration ----
  output logic                 ch_irq         [dma_pkg::NUM_RD_CH + dma_pkg::NUM_WR_CH],
  output dma_pkg::ch_msi_t     ch_msi         [dma_pkg::NUM_RD_CH + dma_pkg::NUM_WR_CH],

  // ---- ATS/PRI Interface (Subsystem <-> Host IOMMU) ----
  output dma_pkg::ats_pri_up_t ats_up,
  input  dma_pkg::ats_pri_dn_t ats_dn
);
  import dma_pkg::*;

  localparam int NUM_CH = NUM_RD_CH + NUM_WR_CH;
  localparam int APB_AW = 20;

  // Internal per-channel request and completion buses
  pcie_req_bus_t ch_req       [NUM_CH];
  logic          ch_req_ready [NUM_CH];
  pcie_cpl_bus_t ch_cpl       [NUM_CH];
  logic          ch_cpl_ready [NUM_CH];

  // Merged arbiter request/completion buses
  pcie_req_bus_t arb_req;
  logic          arb_req_ready;
  pcie_cpl_bus_t arb_cpl;
  logic          arb_cpl_ready;


  ch_ctrl_t      ch_ctrl [NUM_CH];
  ch_stat_t      ch_stat_raw [NUM_CH];
  ch_stat_t      ch_stat     [NUM_CH];
  err_code_e     ch_err_sticky [NUM_CH];
  logic [4:0]    abort_pulse_cnt [NUM_CH];
  logic [NUM_CH-1:0] fault_abort;
  err_code_e         fault_err [NUM_CH];
  logic          rd_en, wr_en, soft_reset;

  always_ff @(posedge core_clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
      for (int i = 0; i < NUM_CH; i++) begin
        ch_err_sticky[i]   <= ERR_NONE;
        abort_pulse_cnt[i] <= '0;
      end
    end else begin
      for (int i = 0; i < NUM_CH; i++) begin
        if (!ch_ctrl[i].enable) begin
          ch_err_sticky[i]   <= ERR_NONE;
          abort_pulse_cnt[i] <= '0;
        end else begin
          if (fault_abort[i] || ch_fault_req[i]) begin
            ch_err_sticky[i]   <= ch_fault_req[i] ? ch_fault_code[i] : fault_err[i];
            abort_pulse_cnt[i] <= 5'd16; // CDC pulse stretch across 100MHz csr_clk
          end else if (abort_pulse_cnt[i] != 0) begin
            abort_pulse_cnt[i] <= abort_pulse_cnt[i] - 1'b1;
          end
        end
      end
    end
  end

  always_comb begin
    for (int i = 0; i < NUM_CH; i++) begin
      ch_stat[i] = ch_stat_raw[i];
      if ((abort_pulse_cnt[i] != 0) || (ch_err_sticky[i] != ERR_NONE)) begin
        ch_stat[i].err       = (ch_err_sticky[i] != ERR_NONE) ? ch_err_sticky[i] : fault_err[i];
        ch_stat[i].abort_irq = (abort_pulse_cnt[i] != 0);
        ch_stat[i].done_irq  = 1'b0;
      end else if (ch_suspend[i]) begin
        ch_stat[i].state = ST_SUSPEND;
      end
    end
  end

  // ---- Per-Channel Movers ----
  genvar g;
  generate
    for (g = 0; g < NUM_CH; g++) begin : g_chan
      dma_channel #(
        .CH_ID      (g),
        .IS_WRITE   (g >= NUM_RD_CH)
      ) u_chan (
        .core_clk   (core_clk),
        .core_rst_n (core_rst_n),
        .axi_clk    (axi_clk),
        .axi_rst_n  (axi_rst_n),
        .ctrl       (ch_ctrl[g]),
        .stat       (ch_stat_raw[g]),
        .mm_m2s     (dev_mm_m2s[g]),
        .mm_s2m     (dev_mm_s2m[g]),
        .st_o       (dev_st_o[g]),
        .st_o_ready (dev_st_o_ready[g]),
        .st_i       (dev_st_i[g]),
        .st_i_ready (dev_st_i_ready[g]),
        .req        (ch_req[g]),
        .req_ready  (ch_req_ready[g]),
        .cpl        (ch_cpl[g]),
        .cpl_ready  (ch_cpl_ready[g]),
        .ecc_ctrl   (ecc_ctrl),
        .fault_req_o     (ch_fault_req[g]),
        .fault_code_o    (ch_fault_code[g]),
        .ecc_corr_o      (ch_ecc_corr[g]),
        .ecc_inj_fired_o (ch_ecc_inj[g])
      );
    end
  endgenerate

  // ---- Arbiter (Multiplex Requests, Demux Completions, WRR QoS) ----
  logic [3:0] ch_qos [NUM_CH];
  always_comb begin
    for (int i = 0; i < NUM_CH; i++) begin
      ch_qos[i] = ch_ctrl[i].qos;
    end
  end

  chan_arbiter #(.NUM_CH(NUM_CH)) u_arb (
    .core_clk     (core_clk),
    .core_rst_n   (core_rst_n),
    .ch_qos       (ch_qos),
    .ch_block     (ch_suspend),
    .req_credit   (req_credit),
    .credit_stall (credit_stall),
    .ch_req       (ch_req),
    .ch_req_ready (ch_req_ready),
    .ch_cpl       (ch_cpl),
    .ch_cpl_ready (ch_cpl_ready),
    .m_req        (arb_req),
    .m_req_ready  (arb_req_ready),
    .m_cpl        (arb_cpl),
    .m_cpl_ready  (arb_cpl_ready)
  );

  // ---- ATS/ATC CSR Interface Signals ----
  logic [31:0]          ats_ctrl;
  logic [31:0]          atc_inval;
  logic                 atc_inval_pulse;
  dma_pkg::atc_status_t atc_stat;

  // ---- PRI fault engine controls/status (M5) ----
  logic [31:0]          pri_ctrl;
  logic [31:0]          pri_status;
  logic [NUM_CH-1:0]    ch_suspend;

  // ---- M6: P2P window, ECC, per-channel fault side-band ----
  logic ecc_corr_subsys, ecc_inj_subsys;
  logic [31:0]          p2p_ctrl;
  logic [63:0]          p2p_base, p2p_limit;
  logic [31:0]          p2p_stat;
  logic [31:0]          ecc_ctrl;
  logic [15:0]          ecc_corr_cnt;
  logic                 ecc_corr_evt, ecc_uncorr_evt, ecc_inj_done;
  logic [NUM_CH-1:0]    ch_fault_req;
  err_code_e            ch_fault_code [NUM_CH];
  logic [NUM_CH-1:0]    ch_ecc_corr;
  logic [NUM_CH-1:0]    ch_ecc_inj;

  // ---- M7: BDP outstanding-read credits + SVM tuning ----
  logic [31:0]     bdp_ctrl, bdp_stat, svm_ctrl, svm_stat;
  logic [15:0]     bdp_stall_cycles, outstanding_peak, outstanding_rd;
  logic            req_credit, credit_stall;

  wire bdp_en        = bdp_ctrl[16];
  wire [15:0] bdp_depth = bdp_ctrl[15:0];
  wire bdp_rd_grant  = host_req.valid && host_req_ready && host_req.req.is_read;
  wire bdp_cpl_done  = host_cpl.valid && host_cpl_ready &&
                       (host_cpl.meta.last || host_cpl.meta1.last);

  assign req_credit = !bdp_en || (bdp_depth == 0) || (outstanding_rd < bdp_depth);
  assign bdp_stat   = {outstanding_peak, bdp_stall_cycles};

  always_ff @(posedge core_clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
      outstanding_rd   <= '0;
      bdp_stall_cycles <= '0;
      outstanding_peak <= '0;
    end else if (|fault_abort) begin
      // Drained pipeline after a fault: drop stale outstanding requests.
      outstanding_rd   <= '0;
      if (outstanding_rd > outstanding_peak) outstanding_peak <= outstanding_rd;
      if (credit_stall && bdp_stall_cycles != 16'hFFFF)
        bdp_stall_cycles <= bdp_stall_cycles + 1'b1;
    end else begin
      if (bdp_rd_grant && !bdp_cpl_done) begin
        outstanding_rd <= outstanding_rd + 1'b1;
      end else if (!bdp_rd_grant && bdp_cpl_done && (outstanding_rd != 0)) begin
        outstanding_rd <= outstanding_rd - 1'b1;
      end
      if (outstanding_rd > outstanding_peak) outstanding_peak <= outstanding_rd;
      if (credit_stall && bdp_stall_cycles != 16'hFFFF)
        bdp_stall_cycles <= bdp_stall_cycles + 1'b1;
    end
  end

  // ---- ATS/PASID/PRI Subsystem (Milestone M4) ----
  ats_pri_subsys #(.NUM_CH(NUM_CH)) u_ats (
    .core_clk        (core_clk),
    .core_rst_n      (core_rst_n),
    .up_req          (arb_req),
    .up_req_ready    (arb_req_ready),
    .up_cpl          (arb_cpl),
    .up_cpl_ready    (arb_cpl_ready),
    .dn_req          (host_req),
    .dn_req_ready    (host_req_ready),
    .dn_cpl          (host_cpl),
    .dn_cpl_ready    (host_cpl_ready),
    .ats_up          (ats_up),
    .ats_dn          (ats_dn),
    .ats_en          (ats_ctrl[0]),
    .pri_en          (pri_ctrl[0]),
    .pri_ctrl        (pri_ctrl),
    .p2p_ctrl        (p2p_ctrl),
    .p2p_base        (p2p_base),
    .p2p_limit       (p2p_limit),
    .ecc_ctrl        (ecc_ctrl),
    .atc_inval_reg   (atc_inval),
    .atc_inval_pulse (atc_inval_pulse),
    .atc_stat        (atc_stat),
    .fault_abort_o   (fault_abort),
    .fault_err_o     (fault_err),
    .ch_suspend_o    (ch_suspend),
    .pri_status_o    (pri_status),
    .p2p_stat        (p2p_stat),
    .ecc_corr_o      (ecc_corr_subsys),
    .ecc_inj_fired_o (ecc_inj_subsys),
    .svm_ctrl        (svm_ctrl),
    .svm_stat        (svm_stat)
  );

  // ---- ECC event aggregation (core domain pulses, stretched for csr_clk) ----
  logic ecc_corr_pulse, ecc_uncorr_pulse, ecc_inj_pulse;
  logic [4:0] ecc_corr_stretch, ecc_uncorr_stretch, ecc_inj_stretch;

  always_comb begin
    ecc_corr_pulse   = ecc_corr_subsys;
    ecc_inj_pulse    = ecc_inj_subsys;
    ecc_uncorr_pulse = 1'b0;
    for (int i = 0; i < NUM_CH; i++) begin
      ecc_corr_pulse   = ecc_corr_pulse   | ch_ecc_corr[i];
      ecc_inj_pulse    = ecc_inj_pulse    | ch_ecc_inj[i];
      ecc_uncorr_pulse = ecc_uncorr_pulse |
                         (fault_abort[i] && (fault_err[i] == ERR_ECC_UNCORR)) |
                         (ch_fault_req[i] && (ch_fault_code[i] == ERR_ECC_UNCORR));
    end
  end

  assign ecc_corr_evt   = (ecc_corr_stretch   != 0);
  assign ecc_uncorr_evt = (ecc_uncorr_stretch != 0);
  assign ecc_inj_done   = (ecc_inj_stretch    != 0);

  always_ff @(posedge core_clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
      ecc_corr_cnt      <= '0;
      ecc_corr_stretch  <= '0;
      ecc_uncorr_stretch <= '0;
      ecc_inj_stretch   <= '0;
    end else begin
      if (ecc_corr_pulse) ecc_corr_cnt <= ecc_corr_cnt + 16'd1;
      ecc_corr_stretch   <= ecc_corr_pulse   ? 5'd16 :
                            ((ecc_corr_stretch   != 0) ? ecc_corr_stretch   - 1'b1 : 5'd0);
      ecc_uncorr_stretch <= ecc_uncorr_pulse ? 5'd16 :
                            ((ecc_uncorr_stretch != 0) ? ecc_uncorr_stretch - 1'b1 : 5'd0);
      ecc_inj_stretch    <= ecc_inj_pulse    ? 5'd16 :
                            ((ecc_inj_stretch    != 0) ? ecc_inj_stretch    - 1'b1 : 5'd0);
    end
  end

  // ---- CSR Register Block (Connected Directly to Top APB) ----
  csr_block #(.NUM_RD_CH(NUM_RD_CH), .NUM_WR_CH(NUM_WR_CH), .APB_AW(APB_AW)) u_csr (
    .csr_clk           (csr_clk),
    .csr_rst_n         (csr_rst_n),
    .paddr             (s_apb_paddr),
    .psel              (s_apb_psel),
    .penable           (s_apb_penable),
    .pwrite            (s_apb_pwrite),
    .pwdata            (s_apb_pwdata),
    .pstrb             (s_apb_pstrb),
    .prdata            (s_apb_prdata),
    .pready            (s_apb_pready),
    .pslverr           (s_apb_pslverr),
    .ch_ctrl           (ch_ctrl),
    .ch_stat           (ch_stat),
    .ch_msi            (ch_msi),
    .ch_irq            (ch_irq),
    .rd_engine_en      (rd_en),
    .wr_engine_en      (wr_en),
    .soft_reset        (soft_reset),
    .ats_ctrl_o        (ats_ctrl),
    .atc_inval_o       (atc_inval),
    .atc_inval_pulse_o (atc_inval_pulse),
    .atc_stat_i        (atc_stat),
    .pri_ctrl_o        (pri_ctrl),
    .pri_status_i      (pri_status),
    .p2p_ctrl_o        (p2p_ctrl),
    .p2p_base_o        (p2p_base),
    .p2p_limit_o       (p2p_limit),
    .ecc_ctrl_o        (ecc_ctrl),
    .p2p_stat_i        (p2p_stat),
    .ecc_corr_cnt_i    (ecc_corr_cnt),
    .ecc_corr_evt_i    (ecc_corr_evt),
    .ecc_uncorr_evt_i  (ecc_uncorr_evt),
    .ecc_inj_done_i    (ecc_inj_done),
    .bdp_ctrl_o        (bdp_ctrl),
    .bdp_stat_i        (bdp_stat),
    .svm_ctrl_o        (svm_ctrl),
    .svm_stat_i        (svm_stat)
  );

endmodule
