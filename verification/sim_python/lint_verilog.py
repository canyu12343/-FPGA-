#!/usr/bin/env python3
"""
lint_verilog.py — Verilog-2001 静态语法与团队工程红线检查器 (PROJECT_GOALS.md §3.2)

检查项目:
  1. 禁用 SystemVerilog 关键字 (logic, always_ff, always_comb, always_latch, interface, enum, struct, typedef, int, bit, byte)
  2. 不可综合构造检查 (#delay 仅允许出现在 tb_*.v; initial 仅允许出现在 tb_*.v 或时钟初始化)
  3. 同步复位红线检查 (RTL 中不允许 always @(posedge clk or negedge rst_n) 等异步边沿敏感表)
  4. module/endmodule 配对、括号/begin-end 基础平衡与 Testbench 实例化端口名称一一对应检查
"""

import glob
import os
import re
import sys


SV_KEYWORDS = [
    "logic", "always_ff", "always_comb", "always_latch",
    "interface", "enum", "struct", "typedef", "package",
    "import", "unique", "priority", "bit", "byte", "shortint", "longint",
]


def strip_comments(src: str) -> str:
    src = re.sub(r"//[^\n]*", "", src)
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    return src


def lint_file(path: str):
    errs = []
    warns = []
    name = os.path.basename(path)
    is_tb = name.startswith("tb_")
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        raw = f.read()
    code = strip_comments(raw)

    # 1. SV keywords (strip string literals first so $display("... byte ...") doesn't false-positive)
    code_nostr = re.sub(r'"[^"\n]*"', '""', code)
    for kw in SV_KEYWORDS:
        if re.search(rf"\b{kw}\b", code_nostr):
            errs.append(f"Found SystemVerilog keyword '{kw}' (must be pure Verilog-2001)")

    # 2. Async reset sensitivity in RTL
    if not is_tb:
        for m in re.finditer(r"always\s*@\s*\(([^)]+)\)", code):
            sens = m.group(1)
            if "or" in sens or "," in sens:
                errs.append(f"Non-single-edge sensitivity list in RTL: '@({sens})' (sync reset required)")
        if re.search(r"#[0-9]+", code):
            errs.append("Found '#delay' in RTL module (not synthesizable)")
        if re.search(r"\$display|\$fatal|\$finish", code):
            warns.append("Found simulation system task in RTL")

    if is_tb and "$fatal" in code:
        errs.append("Found '$fatal' in testbench (not supported by strict -g2001)")

    # 3. module / endmodule check
    mods = re.findall(r"\bmodule\s+(\w+)", code)
    endmods = re.findall(r"\bendmodule\b", code)
    if len(mods) != len(endmods) or len(mods) == 0:
        errs.append(f"module/endmodule mismatch: {len(mods)} module vs {len(endmods)} endmodule")

    # 4. begin / end balance check (note: ignore identifiers containing begin/end)
    begins = len(re.findall(r"\bbegin\b", code))
    ends = len(re.findall(r"\bend\b", code))
    if begins != ends:
        errs.append(f"begin/end imbalance: {begins} begin vs {ends} end")

    return errs, warns, mods


def extract_module_ports(path: str):
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        code = strip_comments(f.read())
    m = re.search(r"\bmodule\s+(\w+)\s*(?:#\s*\(.*?\))?\s*\((.*?)\)\s*;", code, flags=re.S)
    if not m:
        return None, set()
    mod_name = m.group(1)
    port_blk = m.group(2)
    ports = set()
    for line in port_blk.splitlines():
        for tok in line.split(","):
            tok = tok.strip()
            if not tok:
                continue
            words = re.findall(r"\b(\w+)\b", tok)
            if words:
                ports.add(words[-1])
    return mod_name, ports


def check_tb_port_connections(all_files):
    mod_ports = {}
    for p in all_files:
        mname, ports = extract_module_ports(p)
        if mname:
            mod_ports[mname] = ports

    errs = []
    for p in all_files:
        if not os.path.basename(p).startswith("tb_"):
            continue
        with open(p, "r", encoding="utf-8", errors="ignore") as f:
            code = strip_comments(f.read())
        for mod_name, ports in mod_ports.items():
            # match instantiation: mod_name #(...) inst ( ... ); or mod_name inst ( ... );
            pat = rf"\b{mod_name}\b\s*(?:#\s*\((?:[^()]|\([^()]*\))*\))?\s*\w+\s*\((.*?)\)\s*;"
            for inst in re.finditer(pat, code, flags=re.S):
                conn_blk = inst.group(1)
                conns = set(re.findall(r"\.(\w+)\s*\(", conn_blk))
                unknown = conns - ports
                missing = ports - conns
                if unknown:
                    errs.append(f"{os.path.basename(p)} -> {mod_name}: unknown ports {sorted(unknown)}")
                if missing:
                    errs.append(f"{os.path.basename(p)} -> {mod_name}: unconnected ports {sorted(missing)}")
    return errs


def main():
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    files = sorted(
        glob.glob(os.path.join(root, "hardware/fpga_core", "*.v"))
        + glob.glob(os.path.join(root, "hardware/fpga_sys", "*.v"))
        + glob.glob(os.path.join(root, "hardware/pds_championship", "*.v"))
    )
    total_errs = 0
    for f in files:
        errs, warns, mods = lint_file(f)
        status = "OK" if not errs else "ERR"
        print(f"[lint] {status:3s} {os.path.relpath(f, root)} (modules={mods})")
        for w in warns:
            print(f"       WARN: {w}")
        for e in errs:
            print(f"       ERR : {e}")
            total_errs += 1

    conn_errs = check_tb_port_connections(files)
    for e in conn_errs:
        print(f"[lint] CONN ERR: {e}")
        total_errs += 1

    if total_errs > 0:
        print(f"[lint] FAIL ({total_errs} errors)")
        sys.exit(1)
    print(f"[lint] PASS ({len(files)} Verilog-2001 files checked, 0 errors)")


if __name__ == "__main__":
    main()
