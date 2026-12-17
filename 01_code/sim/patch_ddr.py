#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ddr.py -- add the DDR3 memory window and the frame capture path.

Usage
    python3 sim/patch_ddr.py <soc_top with cameras> <out soc_top>

Adds, in one go:
  * a third register window at 0x1000_7000 (R_DDR = 4'd12, group 3 of the read
    data tree)
  * ddr3_ctrl (clk_sys, register interface + toggle handshake)
  * cdc_fifo + ddr3_core (core clock domain, CPU accesses and the frame beat
    stream share one AXI master, CPU wins)
  * the behavioural AXI slave for simulation / the vendor controller for
    synthesis (the IP file set is added by build_full.tcl)
"""
import sys


def die(msg):
    sys.stderr.write("patch_ddr: ERROR: %s\n" % msg)
    sys.exit(1)


def main():
    if len(sys.argv) != 3:
        die("usage: patch_ddr.py <in soc_top.v> <out soc_top.v>")
    src, out = sys.argv[1], sys.argv[2]

    raw = open(src, "rb").read()
    text = raw.decode("latin-1")
    if "ddr3_ctrl" in text:
        die("%s already has the DDR3 window" % src)
    if "stereo_front" not in text:
        die("%s is not the camera stage" % src)

    crlf = "\r\n" in text
    lines = text.replace("\r\n", "\n").split("\n")

    def find(substr, what):
        hits = [i for i, l in enumerate(lines) if substr in l]
        if len(hits) != 1:
            die("%s: %r -> %d hits" % (what, substr, len(hits)))
        return hits[0]

    # ------------------------------------------------------------------
    # 1. stereo_front: replace the frame store read port with the beat stream
    # ------------------------------------------------------------------
    i = find("        .store_re(vis_mem_re),", "front store_re")
    j = i
    while "store_rdata" not in lines[j]:
        j += 1
    lines[i:j + 1] = [
        "        .beat_wen(vis_beat_wen),",
        "        .beat_wdata(vis_beat_wdata),",
        "        .beat_full(vis_beat_full),",
        "        .rst_cam1(rst_cam1),",
        "        .rst_cam2(rst_cam2),",
        "        .beat2_wen(vis_beat2_wen),",
        "        .beat2_wdata(vis_beat2_wdata),",
        "        .beat2_full(vis_beat2_full),",
    ]

    # the three frame store wires go away, the beat wires take their place
    for pat in ("    wire [18:0] vis_store_addr;",
                "    wire [7:0]  vis_store_data;",
                "    wire        vis_mem_re;"):
        k = find(pat, "store wire")
        del lines[k]

    i = find("    stereo_front u_front (", "front instance")
    for k, l in enumerate([
        "    wire        vis_beat_wen;",
        "    wire [271:0] vis_beat_wdata;",
        "    wire        vis_beat_full;",
        "    wire        vis_beat2_wen;",
        "    wire [271:0] vis_beat2_wdata;",
        "    wire        vis_beat2_full;",
    ]):
        lines.insert(i + k, l)

    # ------------------------------------------------------------------
    # 2. response source id / decode / rsel
    # ------------------------------------------------------------------
    i = find("R_I2C=4'd7, R_VIS=4'd8;", "rsel localparam")
    lines[i] = "                     R_I2C=4'd7, R_VIS=4'd8, R_DDR=4'd12;"

    i = find("wire d_is_vis  = vis_block;", "vis decode")
    for k, l in enumerate([
        "",
        "    // DDR3 memory window: 256 bytes at 0x1000_7000",
        "    wire ddr_block = (dbus_req_addr[31:8] == 24'h100070);",
        "    wire d_is_ddr  = ddr_block;",
    ]):
        lines.insert(i + 1 + k, l)

    i = find("else if (d_is_vis)    rsel <= R_VIS;", "rsel capture")
    lines.insert(i + 1, "            else if (d_is_ddr)    rsel <= R_DDR;")

    # ------------------------------------------------------------------
    # 3. read data tree: four groups
    # ------------------------------------------------------------------
    i = find("    wire [31:0] rdata_g2 =", "read data group2")
    j = find("        (rsel[3:2] == 2'd1) ? rdata_g1 : rdata_g2;", "read data mux end")
    lines[i:j + 1] = [
        "    wire [31:0] rdata_g2 =",
        "        (rsel == R_VIS) ? vis_rdata : 32'b0;",
        "    wire [31:0] rdata_g3 =",
        "        (rsel == R_DDR) ? ddr_rdata : 32'b0;",
        "",
        "    assign dbus_rsp_rdata =",
        "        (rsel[3:2] == 2'd0) ? rdata_g0 :",
        "        (rsel[3:2] == 2'd1) ? rdata_g1 :",
        "        (rsel[3:2] == 2'd2) ? rdata_g2 : rdata_g3;",
    ]

    i = find("wire [31:0] uart_rdata, gpio_rdata, i2c_rdata, vis_rdata;", "rdata decl")
    lines[i] = "    wire [31:0] uart_rdata, gpio_rdata, i2c_rdata, vis_rdata, ddr_rdata;"

    # ------------------------------------------------------------------
    # 3b. the window's frame store port becomes the DDR3 beat counter
    # ------------------------------------------------------------------
    i = find("        .mem_raddr(vis_store_addr),", "window mem_raddr")
    j = i
    while "mem_rdata" not in lines[j]:
        j += 1
    lines[i:j + 1] = [
        "        .st_frm_beats(ddr_frm_beats),",
        "        .lb_row(lb_row), .lb_col(lb_col), .lb_data(lb_data),",
        "        .row_addr(row_addr), .row_sel(row_sel), .row_go(row_go),",
        "        .row_busy(row_busy), .row_done(row_done),",
        "        .m_go_tog(m_go_tog), .m_busy(m_busy), .m_done_tog(m_done_tog),",
        "        .m_lbase(m_lbase), .m_rbase(m_rbase), .m_dbase(m_dbase)",
    ]

    # 3c. the window is 64 words wide now (only the vis_regs instance: the I2C
    #     master uses the same slice, so search backwards from the beat counter)
    i = find("        .st_frm_beats(ddr_frm_beats),", "window beat counter")
    while ".req_addr(" not in lines[i]:
        i -= 1
        if i <= 0:
            die("window req_addr not found")
    lines[i] = "        .req_addr(dbus_req_addr[7:2]),"

    # ------------------------------------------------------------------
    # 4. DDR3 blocks after the vision window
    # ------------------------------------------------------------------
    i = find("    vis_regs u_vis (", "vis instance")
    j = i
    while lines[j].strip() != ");":
        j += 1

    block = [
        "",
        "    // ------------------------------------------------------------------",
        "    // DDR3 frame memory",
        "    //   clk_sys    : register window + toggle handshake",
        "    //   core clock : one AXI master shared by the CPU and the frame",
        "    //                capture stream (CPU wins)",
        "    // ------------------------------------------------------------------",
        "    wire        ddr_cmd_req, ddr_cmd_ack, ddr_cmd_we;",
        "    wire [27:0] ddr_cmd_addr;",
        "    wire [31:0] ddr_cmd_wdata, ddr_cmd_rdata;",
        "    wire        core_clk;",
        "    wire        vis_beat_ren, vis_beat2_ren;",
        "    wire        vis_beat_empty, vis_beat2_empty;",
        "    wire [271:0] vis_beat_rdata, vis_beat2_rdata;",
        "    wire [31:0] ddr_frm_beats;",
        "",
        "    cdc_fifo #(.DW(272), .AW(4)) u_beat_fifo (",
        "        .wclk(cam1_pclk), .wrst(rst_cam1),",
        "        .wen(vis_beat_wen), .wdata(vis_beat_wdata), .wfull(vis_beat_full),",
        "        .rclk(core_clk), .rrst(rst),",
        "        .ren(vis_beat_ren), .rdata(vis_beat_rdata), .rempty(vis_beat_empty)",
        "    );",
        "",
        "    cdc_fifo #(.DW(272), .AW(4)) u_beat_fifo2 (",
        "        .wclk(cam2_pclk), .wrst(rst_cam2),",
        "        .wen(vis_beat2_wen), .wdata(vis_beat2_wdata), .wfull(vis_beat2_full),",
        "        .rclk(core_clk), .rrst(rst),",
        "        .ren(vis_beat2_ren), .rdata(vis_beat2_rdata), .rempty(vis_beat2_empty)",
        "    );",
        "",
        "    ddr3_ctrl u_ddr3 (",
        "        .clk(clk_sys), .rst(rst),",
        "        .req_valid(dbus_fire && d_is_ddr),",
        "        .req_we(dbus_req_we),",
        "        .req_addr(dbus_req_addr[4:2]),",
        "        .req_wdata(dbus_req_wdata),",
        "        .rsp_rdata(ddr_rdata),",
        "        .cmd_req(ddr_cmd_req), .cmd_we(ddr_cmd_we),",
        "        .cmd_addr(ddr_cmd_addr), .cmd_wdata(ddr_cmd_wdata),",
        "        .cmd_ack(ddr_cmd_ack), .cmd_rdata(ddr_cmd_rdata),",
        "        .ddr_init_done(ddr_init_done)",
        "    );",
        "",
        "`ifdef SIM_VERILATOR",
        "    assign core_clk = clk_sys;      // the model runs on the system clock",
        "`endif",
        "",
        "    ddr3_core u_ddr3_core (",
        "        .clk(core_clk), .rst(rst),",
        "        .cmd_req(ddr_cmd_req), .cmd_we(ddr_cmd_we),",
        "        .cmd_addr(ddr_cmd_addr), .cmd_wdata(ddr_cmd_wdata),",
        "        .cmd_ack(ddr_cmd_ack), .cmd_rdata(ddr_cmd_rdata),",
        "        .frm1_valid(!vis_beat_empty),  .frm1_data(vis_beat_rdata),  .frm1_ready(vis_beat_ren),",
        "        .frm2_valid(!vis_beat2_empty), .frm2_data(vis_beat2_rdata), .frm2_ready(vis_beat2_ren),",
        "        .frm_beats(ddr_frm_beats),",
        "        .ln_req(ln_req_mux), .ln_addr(ln_addr_mux), .ln_ack(ln_ack_mux),",
        "        .ln_data(rf_rd_data), .ln_valid(ln_valid_mux),",
        "        .frm3_valid(eng_f3_valid), .frm3_data(eng_f3_data), .frm3_ready(eng_f3_ready), .f3_busy(eng_f3_busy),",
        "        .axi_awaddr(ddr_awaddr), .axi_awvalid(ddr_awvalid), .axi_awready(ddr_awready),",
        "        .axi_wdata(ddr_wdata), .axi_wstrb(ddr_wstrb), .axi_wready(ddr_wready),",
        "        .axi_araddr(ddr_araddr), .axi_arvalid(ddr_arvalid), .axi_arready(ddr_arready),",
        "        .axi_rdata(ddr_rdata256), .axi_rvalid(ddr_rvalid)",
        "    );",
        "",
        "`ifdef SIM_VERILATOR",
        "    // device pins idle in simulation",
        "    assign mem_cs_n = 1'b1;   assign mem_rst_n = 1'b1;",
        "    assign mem_ck   = 1'b0;   assign mem_ck_n  = 1'b1;",
        "    assign mem_cke  = 1'b0;   assign mem_ras_n = 1'b1;",
        "    assign mem_cas_n= 1'b1;   assign mem_we_n  = 1'b1;",
        "    assign mem_odt  = 1'b0;",
        "    assign mem_a    = 15'd0;  assign mem_ba    = 3'd0;",
        "    assign mem_dm   = 4'd0;",
        "",
        "    ddr3_axi_model #(.AW(23)) u_ddrmem (",
        "        .clk(core_clk), .rst(rst),",
        "        .axi_awaddr(ddr_awaddr), .axi_awvalid(ddr_awvalid), .axi_awready(ddr_awready),",
        "        .axi_wdata(ddr_wdata), .axi_wstrb(ddr_wstrb), .axi_wready(ddr_wready),",
        "        .axi_araddr(ddr_araddr), .axi_arvalid(ddr_arvalid), .axi_arready(ddr_arready),",
        "        .axi_rdata(ddr_rdata256), .axi_rvalid(ddr_rvalid),",
        "        .init_done(ddr_init_done)",
        "    );",
        "`else",
        "    // ---------------- real Pango DDR3 controller -------------------",
        "    wire ref_clk;",
        "    GTP_INBUFDS u_refclk_buf (",
        "        .O  (ref_clk),",
        "        .I  (ref_clk_p),",
        "        .IB (ref_clk_n)",
        "    );",
        "",
        "    wire ddr_awready_w, ddr_wready_w, ddr_arready_w, ddr_rvalid_w;",
        "    wire [3:0] ddr_wusero_id, ddr_rid;",
        "    wire ddr_wusero_last, ddr_rlast;",
        "    wire [255:0] ddr_rdata256_w;",
        "    wire ddr_init_done_w;",
        "",
        "    ddr3_test u_ddr3_ip (",
        "        .ref_clk                (ref_clk),",
        "        .resetn                 (~rst),",
        "        .core_clk               (core_clk),",
        "        .pll_lock               (),",
        "        .phy_pll_lock           (),",
        "        .gpll_lock              (),",
        "        .rst_gpll_lock          (),",
        "        .ddrphy_cpd_lock        (),",
        "        .ddr_init_done          (ddr_init_done_w),",
        "",
        "        .axi_awaddr             (ddr_awaddr),",
        "        .axi_awuser_ap          (1'b0),",
        "        .axi_awuser_id          (4'd0),",
        "        .axi_awlen              (4'd0),",
        "        .axi_awready            (ddr_awready_w),",
        "        .axi_awvalid            (ddr_awvalid),",
        "",
        "        .axi_wdata              (ddr_wdata),",
        "        .axi_wstrb              (ddr_wstrb),",
        "        .axi_wready             (ddr_wready_w),",
        "        .axi_wusero_id          (ddr_wusero_id),",
        "        .axi_wusero_last        (ddr_wusero_last),",
        "",
        "        .axi_araddr             (ddr_araddr),",
        "        .axi_aruser_ap          (1'b0),",
        "        .axi_aruser_id          (4'd0),",
        "        .axi_arlen              (4'd0),",
        "        .axi_arready            (ddr_arready_w),",
        "        .axi_arvalid            (ddr_arvalid),",
        "",
        "        .axi_rdata              (ddr_rdata256_w),",
        "        .axi_rid                (ddr_rid),",
        "        .axi_rlast              (ddr_rlast),",
        "        .axi_rvalid             (ddr_rvalid_w),",
        "",
        "        .apb_clk                (clk_sys),",
        "        .apb_rst_n              (~rst),",
        "        .apb_sel                (1'b0),",
        "        .apb_enable             (1'b0),",
        "        .apb_addr               (8'd0),",
        "        .apb_write              (1'b0),",
        "        .apb_ready              (),",
        "        .apb_wdata              (16'd0),",
        "        .apb_rdata              (),",
        "",
        "        .mem_cs_n               (mem_cs_n),",
        "        .mem_rst_n              (mem_rst_n),",
        "        .mem_ck                 (mem_ck),",
        "        .mem_ck_n               (mem_ck_n),",
        "        .mem_cke                (mem_cke),",
        "        .mem_ras_n              (mem_ras_n),",
        "        .mem_cas_n              (mem_cas_n),",
        "        .mem_we_n               (mem_we_n),",
        "        .mem_odt                (mem_odt),",
        "        .mem_a                  (mem_a),",
        "        .mem_ba                 (mem_ba),",
        "        .mem_dqs                (mem_dqs),",
        "        .mem_dqs_n              (mem_dqs_n),",
        "        .mem_dq                 (mem_dq),",
        "        .mem_dm                 (mem_dm),",
        "",
        "        .dbg_gate_start         (1'b0),",
        "        .dbg_cpd_start          (1'b0),",
        "        .dbg_ddrphy_rst_n       (1'b1),",
        "        .dbg_gpll_scan_rst      (1'b0),",
        "        .samp_position_dyn_adj  (1'b0),",
        "        .init_samp_position_even(32'd0),",
        "        .init_samp_position_odd (32'd0),",
        "        .wrcal_position_dyn_adj (1'b0),",
        "        .init_wrcal_position    (32'd0),",
        "        .force_read_clk_ctrl    (1'b0),",
        "        .init_slip_step         (16'd0),",
        "        .init_read_clk_ctrl     (12'd0),",
        "        .debug_calib_ctrl       (),",
        "        .dbg_slice_status       (),",
        "        .dbg_slice_state        (),",
        "        .debug_data             (),",
        "        .dbg_dll_upd_state      (),",
        "        .debug_gpll_dps_phase   (),",
        "        .dbg_rst_dps_state      (),",
        "        .dbg_tran_err_rst_cnt   (),",
        "        .dbg_ddrphy_init_fail   (),",
        "        .debug_cpd_offset_adj   (1'b0),",
        "        .debug_cpd_offset_dir   (1'b0),",
        "        .debug_cpd_offset       (10'd0),",
        "        .debug_dps_cnt_dir0     (),",
        "        .debug_dps_cnt_dir1     (),",
        "        .ck_dly_en              (1'b0),",
        "        .init_ck_dly_step       (8'd0),",
        "        .ck_dly_set_bin         (),",
        "        .align_error            (),",
        "        .debug_rst_state        (),",
        "        .debug_cpd_state        ()",
        "    );",
        "",
        "    assign ddr_awready   = ddr_awready_w;",
        "    assign ddr_wready    = ddr_wready_w;",
        "    assign ddr_arready   = ddr_arready_w;",
        "    assign ddr_rvalid    = ddr_rvalid_w;",
        "    assign ddr_rdata256  = ddr_rdata256_w;",
        "    assign ddr_init_done = ddr_init_done_w;",
        "`endif",
        "",
        "    // ---------------- line buffer + row fetch -----------------------",
        "    wire [2:0]   lb_row;",
        "    wire [9:0]   lb_col;",
        "    wire [7:0]   lb_data;",
        "    wire [27:0]  row_addr;",
        "    wire [2:0]   row_sel;",
        "    wire         row_go, row_busy, row_done;",
        "    wire [55:0]  lb_window;",
        "    wire         rf_we;",
        "    wire [2:0]   rf_wrow;",
        "    wire [9:0]   rf_wcol;",
        "    wire [7:0]   rf_wdata;",
        "    wire         rf_rd_req, rf_rd_ack, rf_rd_valid;",
        "    wire [27:0]  rf_rd_addr;",
        "    wire [255:0] rf_rd_data;",
        "    wire [9:0]   lb_row_len = 10'd640;",
        "",
        "    line_buf7 #(.W(1024), .AW(10)) u_lb (",
        "        .clk(core_clk), .rst(rst),",
        "        .we(rf_we), .wrow(rf_wrow), .wcol(rf_wcol), .wdata(rf_wdata),",
        "        .rrow(lb_row), .rcol(lb_col), .rdata(lb_data),",
        "        .wincol(lb_col), .rot(3'd0), .window(lb_window)",
        "    );",
        "",
        "    row_fetch #(.W(1024), .AW(10)) u_rowfetch (",
        "        .clk(core_clk), .rst(rst),",
        "        .start(row_go), .base(row_addr), .row_sel(row_sel), .len(lb_row_len),",
        "        .rd_req(rf_rd_req), .rd_addr(rf_rd_addr), .rd_ack(rf_rd_ack),",
        "        .rd_data(rf_rd_data), .rd_valid(rf_rd_valid),",
        "        .we(rf_we), .wrow(rf_wrow), .wcol(rf_wcol), .wdata(rf_wdata),",
        "        .busy(row_busy), .done(row_done)",
        "    );",
        "",
        "    // ---------------- Census matcher engine -------------------------",
        "    wire         m_go_tog, m_busy, m_done_tog;",
        "    wire [27:0]  m_lbase, m_rbase, m_dbase;",
        "    wire         eng_ln_req, eng_ln_ack;",
        "    wire [27:0]  eng_ln_addr;",
        "    wire         eng_f3_valid, eng_f3_ready, eng_f3_busy;",
        "    wire [271:0] eng_f3_data;",
        "    wire         ln_sel = m_busy;          // engine owns the read port while running",
        "    wire         ln_req_mux  = ln_sel ? eng_ln_req  : rf_rd_req;",
        "    wire [27:0]  ln_addr_mux = ln_sel ? eng_ln_addr : rf_rd_addr;",
        "    wire         ln_ack_mux;",
        "    wire         ln_valid_mux;",
        "    assign rf_rd_ack   = ln_ack_mux   && !ln_sel;",
        "    assign eng_ln_ack  = ln_ack_mux   &&  ln_sel;",
        "    assign rf_rd_valid = ln_valid_mux && !ln_sel;",
        "",
        "    match_engine u_match_eng (",
        "        .clk(core_clk), .rst(rst),",
        "        .go_tog(m_go_tog),",
        "        .img_w(vis_img_w[9:0]), .img_h(vis_img_h[9:0]),",
        "        .left_base(m_lbase), .right_base(m_rbase),",
        "        .disp_base(m_dbase),",
        "        .busy(m_busy), .done_tog(m_done_tog),",
        "        .ln_req(eng_ln_req), .ln_addr(eng_ln_addr), .ln_ack(eng_ln_ack),",
        "        .ln_data(rf_rd_data), .ln_valid(ln_valid_mux && ln_sel),",
        "        .f3_valid(eng_f3_valid), .f3_data(eng_f3_data), .f3_ready(eng_f3_ready),",
        "        .f3_busy(eng_f3_busy)",
        "    );",
    ]
    for k, l in enumerate(block):
        lines.insert(j + 1 + k, l)

    # ------------------------------------------------------------------
    # 5. DDR3 device pins + AXI/beat wires
    # ------------------------------------------------------------------
    i = find("    output wire        cam2_reset", "last camera port")
    lines[i] = "    output wire        cam2_reset,"
    ports = []
    for name, w in [("mem_cs_n", 1), ("mem_rst_n", 1), ("mem_ck", 1), ("mem_ck_n", 1),
                    ("mem_cke", 1), ("mem_ras_n", 1), ("mem_cas_n", 1), ("mem_we_n", 1),
                    ("mem_odt", 1), ("mem_a", 15), ("mem_ba", 3), ("mem_dm", 4)]:
        ports.append("    output wire %s %s," % ("[%d:0]" % (w - 1) if w > 1 else "      ", name))
    for name, w in [("mem_dqs", 4), ("mem_dqs_n", 4), ("mem_dq", 32)]:
        ports.append("    inout  wire [%d:0]  %s," % (w - 1, name))
    ports.append("    input  wire        ref_clk_p,")
    ports.append("    input  wire        ref_clk_n")
    for k, l in enumerate(ports):
        lines.insert(i + 1 + k, l)

    i = find("    wire [31:0] uart_rdata, gpio_rdata, i2c_rdata, vis_rdata, ddr_rdata;", "axi decl base")
    for k, l in enumerate([
        "    wire [27:0]  ddr_awaddr;",
        "    wire         ddr_awvalid, ddr_awready;",
        "    wire [255:0] ddr_wdata;",
        "    wire [31:0]  ddr_wstrb;",
        "    wire         ddr_wready;",
        "    wire [27:0]  ddr_araddr;",
        "    wire         ddr_arvalid, ddr_arready;",
        "    wire [255:0] ddr_rdata256;",
        "    wire         ddr_rvalid;",
        "    wire         ddr_init_done;",
    ]):
        lines.insert(i + 1 + k, l)

    body = "\r\n".join(lines) if crlf else "\n".join(lines)
    open(out, "wb").write(body.encode("latin-1"))
    print("patch_ddr: wrote %s (%d lines, %s)" % (out, len(lines), "CRLF" if crlf else "LF"))


if __name__ == "__main__":
    main()
