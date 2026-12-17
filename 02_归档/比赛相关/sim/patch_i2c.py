#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_i2c.py -- generate the I2C-enabled SoC top level.

Usage
    python3 sim/patch_i2c.py <base soc_top.v> <out soc_top.v>

Why
    The RTL of this project is never edited by hand: every functional change is
    produced by a patch script so that the baseline stays reproducible.  This
    script adds the P0-1 peripheral (the I2C/SCCB master at 0x1000_5000) to the
    pristine SoC top level.

What is inserted
    1. three open drain pad pairs on the top level port list
    2. a new dbus response source (R_I2C = 3'd7) and the 0x1000_5000 decode
    3. the i2c_master instance

The baseline file is only read, never written.  Every anchor is asserted so a
silent "patched the wrong file" cannot happen.
"""
import sys


def die(msg):
    sys.stderr.write("patch_i2c: ERROR: %s\n" % msg)
    sys.exit(1)


def main():
    if len(sys.argv) != 3:
        die("usage: patch_i2c.py <base soc_top.v> <out soc_top.v>")
    base, out = sys.argv[1], sys.argv[2]

    raw = open(base, "rb").read()
    text = raw.decode("latin-1")

    if "u_i2c" in text or "i2c_master" in text:
        die("%s already contains the I2C master (refusing to patch twice)" % base)

    # normalise to bare LF while patching, restore the original ending on write
    crlf = "\r\n" in text
    lines = text.replace("\r\n", "\n").split("\n")
    nl = ""

    def find(substr, what, unique=True):
        hits = [i for i, l in enumerate(lines) if substr in l]
        if not hits:
            die("anchor not found: %s (%r)" % (what, substr))
        if unique and len(hits) != 1:
            die("anchor not unique: %s (%r) -> %d hits" % (what, substr, len(hits)))
        return hits[0]

    def insert_after(idx, new_lines):
        for k, l in enumerate(new_lines):
            lines.insert(idx + 1 + k, l + nl)

    def replace_line(idx, new_lines):
        for k, l in enumerate(new_lines):
            lines.insert(idx + k, l + nl)
        del lines[idx + len(new_lines)]

    # ------------------------------------------------------------------
    # 1. top level ports
    # ------------------------------------------------------------------
    i = find("input  wire        key", "top level port list")
    replace_line(i, [
        "    input  wire        key,",
        "    inout  wire [2:0]  i2c_scl,       // open drain SCL, bus 0/1/2",
        "    inout  wire [2:0]  i2c_sda        // open drain SDA, bus 0/1/2",
    ])

    # ------------------------------------------------------------------
    # 2. response source id
    # ------------------------------------------------------------------
    i = find("R_CLINT=3'd6;", "rsel localparam")
    replace_line(i, ["                     R_CNT=3'd3, R_UART=3'd4, R_GPIO=3'd5, R_CLINT=3'd6,",
                     "                     R_I2C=3'd7;"])

    # ------------------------------------------------------------------
    # 3. address decode
    # ------------------------------------------------------------------
    i = find("wire d_is_clint  = clint_block;", "clint decode")
    insert_after(i, [
        "",
        "    // I2C / SCCB master: 128 byte window at 0x1000_5000 (8 x 32 bit regs)",
        "    wire i2c_block = (dbus_req_addr[31:7] == 25'h2000A0);",
        "    wire d_is_i2c  = i2c_block;",
    ])

    # ------------------------------------------------------------------
    # 4. response source capture + read data mux
    # ------------------------------------------------------------------
    i = find("else if (d_is_clint)  rsel <= R_CLINT;", "rsel capture")
    insert_after(i, ["            else if (d_is_i2c)    rsel <= R_I2C;"])

    i = find("wire [31:0] uart_rdata, gpio_rdata;", "read data declaration")
    replace_line(i, ["    wire [31:0] uart_rdata, gpio_rdata, i2c_rdata;"])

    i = find("(rsel == R_CLINT) ? clint_rdata : 32'b0;", "read data mux")
    replace_line(i, ["        (rsel == R_CLINT) ? clint_rdata :",
                     "        (rsel == R_I2C)   ? i2c_rdata : 32'b0;"])

    # ------------------------------------------------------------------
    # 5. instance, right after the GPIO instance
    # ------------------------------------------------------------------
    i = find(".led(led_cpu), .key(key)", "gpio instance")
    if ");" not in lines[i + 1]:
        die("unexpected text after the gpio instance")
    insert_after(i + 1, [
        "",
        "    // ------------------------------------------------------------------",
        "    // I2C / SCCB master (0x1000_5000), one engine, three bus ports",
        "    //   bus 0 : on board HDMI TX chip   (hd_scl / hd_sda)",
        "    //   bus 1 : stereo camera 1 SCCB    (cmos1_scl / cmos1_sda)",
        "    //   bus 2 : stereo camera 2 SCCB    (cmos2_scl / cmos2_sda)",
        "    // ------------------------------------------------------------------",
        "    i2c_master #(.CLK_FREQ(111480000)) u_i2c (",
        "        .clk(clk_sys), .rst(rst),",
        "        .req_valid(dbus_fire && d_is_i2c),",
        "        .req_we(dbus_req_we),",
        "        .req_addr(dbus_req_addr[6:2]),",
        "        .req_wdata(dbus_req_wdata),",
        "        .rsp_rdata(i2c_rdata),",
        "        .scl(i2c_scl),",
        "        .sda(i2c_sda)",
        "    );",
    ])

    body = "\r\n".join(lines) if crlf else "\n".join(lines)
    open(out, "wb").write(body.encode("latin-1"))
    print("patch_i2c: wrote %s (%d lines, %s line endings)"
          % (out, len(lines), "CRLF" if crlf else "LF"))


if __name__ == "__main__":
    main()
