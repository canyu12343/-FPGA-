#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ddr_ip.py -- wire the real Pango DDR3 controller into the SoC.

Usage
    python3 sim/patch_ddr_ip.py <soc_top with DDR3 window> <out soc_top>

Layout after the patch:

    clk_sys domain : ddr3_ctrl (registers + toggle handshake)
    core_clk domain: ddr3_axi_master + the controller (or its behavioural model)

The two domains only exchange two toggle bits; the command payload is stable
from request to acknowledge, so no multi bit CDC is needed.
"""
import sys

MEM_OUT = [("mem_cs_n", 1), ("mem_rst_n", 1), ("mem_ck", 1), ("mem_ck_n", 1),
           ("mem_cke", 1), ("mem_ras_n", 1), ("mem_cas_n", 1), ("mem_we_n", 1),
           ("mem_odt", 1), ("mem_a", 15), ("mem_ba", 3), ("mem_dm", 4)]
MEM_INOUT = [("mem_dqs", 4), ("mem_dqs_n", 4), ("mem_dq", 32)]


def die(msg):
    sys.stderr.write("patch_ddr_ip: ERROR: %s\n" % msg)
    sys.exit(1)


def main():
    if len(sys.argv) != 3:
        die("usage: patch_ddr_ip.py <in soc_top.v> <out soc_top.v>")
    src, out = sys.argv[1], sys.argv[2]
    raw = open(src, "rb").read()
    text = raw.decode("latin-1")
    if "GTP_INBUFDS" in text:
        die("%s already has the DDR3 controller" % src)
    if "ddr3_axi_model" not in text:
        die("%s is not the DDR3 window stage" % src)

    crlf = "\r\n" in text
    lines = text.replace("\r\n", "\n").split("\n")

    def find(substr, what):
        hits = [i for i, l in enumerate(lines) if substr in l]
        if len(hits) != 1:
            die("%s: %r -> %d hits" % (what, substr, len(hits)))
        return hits[0]

    # ------------------------------------------------------------------
    # 1. device pins
    # ------------------------------------------------------------------
    i = find("    output wire        cam2_reset", "last camera port")
    lines[i] = "    output wire        cam2_reset,"
    ports = []
    for name, w in MEM_OUT:
        ports.append("    output wire %s %s," % ("[%d:0]" % (w - 1) if w > 1 else "      ", name))
    for name, w in MEM_INOUT:
        ports.append("    inout  wire [%d:0]  %s," % (w - 1, name))
    ports.append("    input  wire        ref_clk_p,")
    ports.append("    input  wire        ref_clk_n")
    for k, l in enumerate(ports):
        lines.insert(i + 1 + k, l)

    # ------------------------------------------------------------------
    # 2. replace the whole DDR3 access block
    # ------------------------------------------------------------------
    j0 = find("    ddr3_ctrl u_ddr3 (", "ddr3_ctrl instance")
    j1 = find("    assign ddr_init_done = 1'b0;", "old tie off end")
    # the `endif right after that line closes the sim/real branch
    j1 += 1
    while lines[j1].strip() != "`endif":
        j1 += 1

    inst = [
        "    // ------------------------------------------------------------------",
        "    // DDR3: register side on clk_sys, AXI master on the controller core",
        "    // clock.  Only two toggle bits cross the clock boundary.",
        "    // ------------------------------------------------------------------",
        "    wire        ddr_cmd_req, ddr_cmd_ack, ddr_cmd_we;",
        "    wire [27:0] ddr_cmd_addr;",
        "    wire [31:0] ddr_cmd_wdata, ddr_cmd_rdata;",
        "    wire        core_clk;",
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
        "    ddr3_axi_master u_ddr3_axi (",
        "        .clk(core_clk), .rst(rst),",
        "        .cmd_req(ddr_cmd_req), .cmd_we(ddr_cmd_we),",
        "        .cmd_addr(ddr_cmd_addr), .cmd_wdata(ddr_cmd_wdata),",
        "        .cmd_ack(ddr_cmd_ack), .cmd_rdata(ddr_cmd_rdata),",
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
        "    ddr3_axi_model #(.AW(20)) u_ddrmem (",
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
    ]
    lines[j0:j1 + 1] = inst

    body = "\r\n".join(lines) if crlf else "\n".join(lines)
    open(out, "wb").write(body.encode("latin-1"))
    print("patch_ddr_ip: wrote %s (%d lines, %s)" % (out, len(lines), "CRLF" if crlf else "LF"))


if __name__ == "__main__":
    main()
