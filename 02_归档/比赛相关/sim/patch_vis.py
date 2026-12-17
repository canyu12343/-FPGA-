#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_vis.py -- add the vision pipeline register window to the SoC.

Usage
    python3 sim/patch_vis.py <soc_top with I2C> <out soc_top>

Input is the verified I2C stage (`vsrc/soc_top_i2c.v`), output is the final
top level used by both Verilator and PDS.  The patch

    1. widens the response-source id from 3 to 4 bits and adds R_VIS
    2. decodes the 0x1000_6000 window
    3. **restructures the read data mux into a two level tree** (the old seven
       deep conditional chain was on the CPU load path; the tree is shorter than
       the six source chain we had before the I2C round)
    4. instantiates vis_regs with its pipeline side tied off for now

The baseline file is only read, never written.  Every anchor is asserted.
"""
import sys


def die(msg):
    sys.stderr.write("patch_vis: ERROR: %s\n" % msg)
    sys.exit(1)


def main():
    if len(sys.argv) != 3:
        die("usage: patch_vis.py <in soc_top.v> <out soc_top.v>")
    src, out = sys.argv[1], sys.argv[2]

    raw = open(src, "rb").read()
    text = raw.decode("latin-1")

    if "u_vis" in text or "vis_regs" in text:
        die("%s already contains the vision window (refusing to patch twice)" % src)
    for need in ("i2c_master", "R_I2C"):
        if need not in text:
            die("%s is not the I2C stage (missing %r)" % (src, need))

    crlf = "\r\n" in text
    lines = text.replace("\r\n", "\n").split("\n")

    def find(substr, what, unique=True):
        hits = [i for i, l in enumerate(lines) if substr in l]
        if not hits:
            die("anchor not found: %s (%r)" % (what, substr))
        if unique and len(hits) != 1:
            die("anchor not unique: %s (%r) -> %d" % (what, substr, len(hits)))
        return hits[0]

    def replace_block(first_substr, last_substr, new_lines, what):
        """replace the inclusive line range [first .. last]"""
        i = find(first_substr, what, unique=True)
        j = i
        guard = 0
        while last_substr not in lines[j]:
            j += 1
            guard += 1
            if guard > 40:
                die("block end not found for %s" % what)
        lines[i:j + 1] = new_lines

    # ------------------------------------------------------------------
    # 1. response source ids: 4 bit, plus R_VIS
    # ------------------------------------------------------------------
    replace_block(
        "localparam [2:0] R_NONE=3'd0", "R_I2C=3'd7;",
        ["    localparam [3:0] R_NONE=4'd0, R_IMEM=4'd1, R_DMEM=4'd2,",
         "                     R_CNT=4'd3, R_UART=4'd4, R_GPIO=4'd5, R_CLINT=4'd6,",
         "                     R_I2C=4'd7, R_VIS=4'd8;"],
        "rsel localparam")

    i = find("reg [2:0] rsel;", "rsel register")
    lines[i] = "    reg [3:0] rsel;"

    # ------------------------------------------------------------------
    # 2. address decode
    # ------------------------------------------------------------------
    i = find("wire d_is_i2c  = i2c_block;", "i2c decode")
    for k, l in enumerate([
        "",
        "    // Vision pipeline register window: 128 byte window at 0x1000_6000",
        "    wire vis_block = (dbus_req_addr[31:8] == 24'h100060);",
        "    wire d_is_vis  = vis_block;",
    ]):
        lines.insert(i + 1 + k, l)

    i = find("else if (d_is_i2c)    rsel <= R_I2C;", "rsel capture")
    lines.insert(i + 1, "            else if (d_is_vis)    rsel <= R_VIS;")

    # ------------------------------------------------------------------
    # 3. read data mux: two level tree instead of the deep chain
    # ------------------------------------------------------------------
    replace_block(
        "wire [31:0] uart_rdata, gpio_rdata, i2c_rdata;",
        "(rsel == R_I2C)   ? i2c_rdata : 32'b0;",
        ["    wire [31:0] uart_rdata, gpio_rdata, i2c_rdata, vis_rdata;",
         "",
         "    // Two level read data tree: group 0 = internal memories, group 1 =",
         "    // peripherals, group 2 = vision window.  Keeps the CPU load-data path",
         "    // shorter than the original flat conditional chain.",
         "    wire [31:0] rdata_g0 =",
         "        (rsel == R_IMEM) ? imem_dbus_out :",
         "        (rsel == R_DMEM) ? dmem_out :",
         "        (rsel == R_CNT)  ? cycle_count : 32'b0;",
         "    wire [31:0] rdata_g1 =",
         "        (rsel == R_UART)  ? uart_rdata  :",
         "        (rsel == R_GPIO)  ? gpio_rdata  :",
         "        (rsel == R_CLINT) ? clint_rdata :",
         "                            i2c_rdata;",
         "    wire [31:0] rdata_g2 =",
         "        (rsel == R_VIS) ? vis_rdata : 32'b0;",
         "",
         "    assign dbus_rsp_rdata =",
         "        (rsel[3:2] == 2'd0) ? rdata_g0 :",
         "        (rsel[3:2] == 2'd1) ? rdata_g1 : rdata_g2;"],
        "read data mux")

    # ------------------------------------------------------------------
    # 4. instance, after the I2C master
    # ------------------------------------------------------------------
    i = find(".sda(i2c_sda)", "i2c instance")
    if ");" not in lines[i + 1]:
        die("unexpected text after the i2c instance")
    lines[i + 2:i + 2] = [
        "",
        "    // ------------------------------------------------------------------",
        "    // Vision pipeline register window (0x1000_6000).",
        "    // The pipeline side is tied off until the stereo pipeline is added;",
        "    // st_present = 0 tells software that no pipeline is instantiated yet.",
        "    // ------------------------------------------------------------------",
        "    wire [7:0]  vis_disp_range;",
        "    wire [3:0]  vis_win_size;",
        "    wire [15:0] vis_thresh;",
        "    wire [15:0] vis_roi_x0, vis_roi_y0, vis_roi_x1, vis_roi_y1;",
        "    wire [15:0] vis_img_w, vis_img_h;",
        "    wire        vis_cont, vis_mode, vis_start, vis_reset;",
        "",
        "    vis_regs u_vis (",
        "        .clk(clk_sys), .rst(rst),",
        "        .req_valid(dbus_fire && d_is_vis),",
        "        .req_we(dbus_req_we),",
        "        .req_addr(dbus_req_addr[6:2]),",
        "        .req_wdata(dbus_req_wdata),",
        "        .rsp_rdata(vis_rdata),",
        "        .cfg_disp_range(vis_disp_range),",
        "        .cfg_win_size(vis_win_size),",
        "        .cfg_thresh(vis_thresh),",
        "        .cfg_roi_x0(vis_roi_x0),",
        "        .cfg_roi_y0(vis_roi_y0),",
        "        .cfg_roi_x1(vis_roi_x1),",
        "        .cfg_roi_y1(vis_roi_y1),",
        "        .cfg_img_w(vis_img_w),",
        "        .cfg_img_h(vis_img_h),",
        "        .cfg_cont(vis_cont),",
        "        .cfg_mode(vis_mode),",
        "        .start_pulse(vis_start),",
        "        .reset_pulse(vis_reset),",
        "        .st_present(1'b0),      // no pipeline yet",
        "        .st_busy(1'b0),",
        "        .st_done(1'b0),",
        "        .st_overflow(1'b0),",
        "        .st_frame_cnt(32'd0),",
        "        .st_disp0(10'd0),",
        "        .st_depth0(32'd0),",
        "        .st_invalid_cnt(32'd0),",
        "        .st_pix_cnt(32'd0),",
        "        .st_line_cnt(16'd0)",
        "    );",
    ]

    body = "\r\n".join(lines) if crlf else "\n".join(lines)
    open(out, "wb").write(body.encode("latin-1"))
    print("patch_vis: wrote %s (%d lines, %s)" % (out, len(lines), "CRLF" if crlf else "LF"))


if __name__ == "__main__":
    main()
