#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_cam.py -- add the stereo DVP capture front end to the SoC.

Usage
    python3 sim/patch_cam.py <soc_top with I2C+window> <out soc_top>

Input is the verified P0-2 stage (`vsrc/soc_top_vis.v`), output is the final
top level.  The patch

    1. adds the 24 DVP pins (two OV5640 cameras) as top level ports
    2. adds a ~9 ms power-on reset for both sensors
    3. instantiates stereo_front and connects its statistics to vis_regs
       (the register window keeps its map, PRESENT now reads 1)

The baseline file is only read, never written.  Every anchor is asserted.
"""
import sys


def die(msg):
    sys.stderr.write("patch_cam: ERROR: %s\n" % msg)
    sys.exit(1)


def main():
    if len(sys.argv) != 3:
        die("usage: patch_cam.py <in soc_top.v> <out soc_top.v>")
    src, out = sys.argv[1], sys.argv[2]

    raw = open(src, "rb").read()
    text = raw.decode("latin-1")

    if "stereo_front" in text:
        die("%s already contains the capture front end" % src)
    for need in ("vis_regs", "i2c_master"):
        if need not in text:
            die("%s is not the P0-2 stage (missing %r)" % (src, need))

    crlf = "\r\n" in text
    lines = text.replace("\r\n", "\n").split("\n")

    def find(substr, what, unique=True):
        hits = [i for i, l in enumerate(lines) if substr in l]
        if not hits:
            die("anchor not found: %s (%r)" % (what, substr))
        if unique and len(hits) != 1:
            die("anchor not unique: %s (%r) -> %d" % (what, substr, len(hits)))
        return hits[0]

    # ------------------------------------------------------------------
    # 1. DVP ports
    # ------------------------------------------------------------------
    i = find("inout  wire [2:0]  i2c_sda", "i2c_sda port")
    lines[i] = "    inout  wire [2:0]  i2c_sda,        // open drain SDA, bus 0/1/2"
    for k, l in enumerate([
        "    // camera 1 DVP (OV5640, MES-FMC-LPC-IO J2)",
        "    input  wire        cam1_pclk,",
        "    input  wire        cam1_vsync,",
        "    input  wire        cam1_href,",
        "    input  wire [7:0]  cam1_data,",
        "    output wire        cam1_reset,",
        "    // camera 2 DVP (OV5640, MES-FMC-LPC-IO J2)",
        "    input  wire        cam2_pclk,",
        "    input  wire        cam2_vsync,",
        "    input  wire        cam2_href,",
        "    input  wire [7:0]  cam2_data,",
        "    output wire        cam2_reset",
    ]):
        lines.insert(i + 1 + k, l)

    # ------------------------------------------------------------------
    # 2. front end + power-on reset, right before the register window
    # ------------------------------------------------------------------
    i = find("vis_regs u_vis (", "vis_regs instance")
    for k, l in enumerate([
        "    // ------------------------------------------------------------------",
        "    // Stereo DVP capture front end (two OV5640 receivers, one per pclk",
        "    // domain) and the camera power-on reset (~9.4 ms at 111.48 MHz).",
        "    // ------------------------------------------------------------------",
        "    reg [19:0] cam_por;",
        "    always @(posedge clk_sys) begin",
        "        if (rst) cam_por <= 20'd0;",
        "        else if (!cam_por[19]) cam_por <= cam_por + 20'd1;",
        "    end",
        "    assign cam1_reset = cam_por[19];",
        "    assign cam2_reset = cam_por[19];",
        "",
        "    wire [31:0] vis_frame_cnt, vis_pix_cnt, vis_frame_cnt2, vis_sync_err;",
        "    wire [15:0] vis_line_cnt;",
        "    wire        vis_busy, vis_done, vis_present, vis_overflow;",
        "    wire [31:0] vis_frame_sum, vis_grab_bytes;",
        "    wire [18:0] vis_store_addr;",
        "    wire [7:0]  vis_store_data;",
        "    wire        vis_mem_re;",
        "",
        "    stereo_front u_front (",
        "        .clk(clk_sys), .rst(rst),",
        "        .cam1_pclk(cam1_pclk), .cam1_vsync(cam1_vsync),",
        "        .cam1_href(cam1_href), .cam1_data(cam1_data),",
        "        .cam2_pclk(cam2_pclk), .cam2_vsync(cam2_vsync),",
        "        .cam2_href(cam2_href), .cam2_data(cam2_data),",
        "        .store_re(vis_mem_re),",
        "        .store_raddr(vis_store_addr),",
        "        .store_rdata(vis_store_data),",
        "        .st_frame_cnt(vis_frame_cnt),",
        "        .st_line_cnt(vis_line_cnt),",
        "        .st_pix_cnt(vis_pix_cnt),",
        "        .st_busy(vis_busy),",
        "        .st_done(vis_done),",
        "        .st_present(vis_present),",
        "        .st_overflow(vis_overflow),",
        "        .st_frame_cnt2(vis_frame_cnt2),",
        "        .st_sync_err(vis_sync_err),",
        "        .st_frame_sum(vis_frame_sum),",
        "        .st_grab_bytes(vis_grab_bytes)",
        "    );",
    ]):
        lines.insert(i + k, l)

    # ------------------------------------------------------------------
    # 3. wire the window's status inputs to the front end
    # ------------------------------------------------------------------
    j0 = find(".st_present(1'b0)", "window status tie off")
    j1 = find(".st_line_cnt(16'd0)", "window status tie off end")
    lines[j0:j1 + 1] = [
        "        .st_present(vis_present),",
        "        .st_busy(vis_busy),",
        "        .st_done(vis_done),",
        "        .st_overflow(vis_overflow),",
        "        .st_frame_cnt(vis_frame_cnt),",
        "        .st_disp0(10'd0),",
        "        .st_depth0(32'd0),",
        "        .st_invalid_cnt(32'd0),",
        "        .st_pix_cnt(vis_pix_cnt),",
        "        .st_line_cnt(vis_line_cnt),",
        "        .st_frame_cnt2(vis_frame_cnt2),",
        "        .st_sync_err(vis_sync_err),",
        "        .st_frame_sum(vis_frame_sum),",
        "        .st_grab_bytes(vis_grab_bytes),",
        "        .mem_raddr(vis_store_addr),",
        "        .mem_re(vis_mem_re),",
        "        .mem_rdata(vis_store_data)",
    ]

    body = "\r\n".join(lines) if crlf else "\n".join(lines)
    open(out, "wb").write(body.encode("latin-1"))
    print("patch_cam: wrote %s (%d lines, %s)" % (out, len(lines), "CRLF" if crlf else "LF"))


if __name__ == "__main__":
    main()
