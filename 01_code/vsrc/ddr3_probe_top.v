//=============================================================================
// ddr3_probe_top.v -- feasibility probe: can PDS elaborate/synthesise the
//                     vendor DDR3 controller inside our project?
//-----------------------------------------------------------------------------
//  This file is NOT part of the SoC.  It only exists to answer "does the IP
//  compile in our flow" before committing to the full integration.
//  The AXI master is a dummy (never issues a transaction); everything is tied
//  to safe zeros; only the mem_* pins come out.
//=============================================================================
module ddr3_probe_top (
    input  wire        ref_clk,
    input  wire        rstn,
    output wire        led,
    // DDR3 device pins
    output wire        mem_cs_n,
    output wire        mem_rst_n,
    output wire        mem_ck,
    output wire        mem_ck_n,
    output wire        mem_cke,
    output wire        mem_ras_n,
    output wire        mem_cas_n,
    output wire        mem_we_n,
    output wire        mem_odt,
    output wire [14:0] mem_a,
    output wire [2:0]  mem_ba,
    inout  wire [3:0]  mem_dqs,
    inout  wire [3:0]  mem_dqs_n,
    inout  wire [31:0] mem_dq,
    output wire [3:0]  mem_dm
);
    localparam CTRL_ADDR_WIDTH = 28;

    wire        core_clk, pll_lock, phy_pll_lock, gpll_lock, rst_gpll_lock;
    wire        ddrphy_cpd_lock, ddr_init_done;
    wire        axi_awready, axi_wready, axi_arready, axi_rvalid, axi_rlast;
    wire [31:0] axi_rdata;
    wire [3:0]  axi_rid;
    wire        axi_wusero_last;
    wire [3:0]  axi_wusero_id;
    wire        apb_ready;
    wire [15:0] apb_rdata;

    assign led = ddr_init_done;

    ddr3_test u_ddr3 (
        .ref_clk                (ref_clk),
        .resetn                 (rstn),
        .core_clk               (core_clk),
        .pll_lock               (pll_lock),
        .phy_pll_lock           (phy_pll_lock),
        .gpll_lock              (gpll_lock),
        .rst_gpll_lock          (rst_gpll_lock),
        .ddrphy_cpd_lock        (ddrphy_cpd_lock),
        .ddr_init_done          (ddr_init_done),

        .axi_awaddr             (28'd0),
        .axi_awuser_ap          (1'b0),
        .axi_awuser_id          (4'd0),
        .axi_awlen              (4'd0),
        .axi_awready            (axi_awready),
        .axi_awvalid            (1'b0),

        .axi_wdata              (256'd0),
        .axi_wstrb              (32'd0),
        .axi_wready             (axi_wready),
        .axi_wusero_id          (axi_wusero_id),
        .axi_wusero_last        (axi_wusero_last),

        .axi_araddr             (28'd0),
        .axi_aruser_ap          (1'b0),
        .axi_aruser_id          (4'd0),
        .axi_arlen              (4'd0),
        .axi_arready            (axi_arready),
        .axi_arvalid            (1'b0),

        .axi_rdata              (axi_rdata),
        .axi_rid                (axi_rid),
        .axi_rlast              (axi_rlast),
        .axi_rvalid             (axi_rvalid),

        .apb_clk                (ref_clk),
        .apb_rst_n              (rstn),
        .apb_sel                (1'b0),
        .apb_enable             (1'b0),
        .apb_addr               (8'd0),
        .apb_write              (1'b0),
        .apb_ready              (apb_ready),
        .apb_wdata              (16'd0),
        .apb_rdata              (apb_rdata),

        .mem_cs_n               (mem_cs_n),
        .mem_rst_n              (mem_rst_n),
        .mem_ck                 (mem_ck),
        .mem_ck_n               (mem_ck_n),
        .mem_cke                (mem_cke),
        .mem_ras_n              (mem_ras_n),
        .mem_cas_n              (mem_cas_n),
        .mem_we_n               (mem_we_n),
        .mem_odt                (mem_odt),
        .mem_a                  (mem_a),
        .mem_ba                 (mem_ba),
        .mem_dqs                (mem_dqs),
        .mem_dqs_n              (mem_dqs_n),
        .mem_dq                 (mem_dq),
        .mem_dm                 (mem_dm),

        .dbg_gate_start         (1'b0),
        .dbg_cpd_start          (1'b0),
        .dbg_ddrphy_rst_n       (1'b1),
        .dbg_gpll_scan_rst      (1'b0),
        .samp_position_dyn_adj  (1'b0),
        .init_samp_position_even(32'd0),
        .init_samp_position_odd (32'd0),
        .wrcal_position_dyn_adj (1'b0),
        .init_wrcal_position    (32'd0),
        .force_read_clk_ctrl    (1'b0),
        .init_slip_step         (16'd0),
        .init_read_clk_ctrl     (12'd0),
        .debug_calib_ctrl       (),
        .dbg_slice_status       (),
        .dbg_slice_state        (),
        .debug_data             (),
        .dbg_dll_upd_state      (),
        .debug_gpll_dps_phase   (),
        .dbg_rst_dps_state      (),
        .dbg_tran_err_rst_cnt   (),
        .dbg_ddrphy_init_fail   (),
        .debug_cpd_offset_adj   (1'b0),
        .debug_cpd_offset_dir   (1'b0),
        .debug_cpd_offset       (10'd0),
        .debug_dps_cnt_dir0     (),
        .debug_dps_cnt_dir1     (),
        .ck_dly_en              (1'b0),
        .init_ck_dly_step       (8'd0),
        .ck_dly_set_bin         (),
        .align_error            (),
        .debug_rst_state        (),
        .debug_cpd_state        ()
    );

endmodule
