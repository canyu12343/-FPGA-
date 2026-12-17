#!/usr/bin/env python3
# 硬件二分：hw_bisect.py <src.v> <dst.v> <mode>
#   mode = nopair   : dual_ok 恒 0（关配对，保留 2 宽取指 + D 两槽）
#   mode = nowrite : 去掉 lane1 的第二写口（regs 只留 1 个写口）
#   mode = nofwd   : 去掉 lane1 的 c1x/c1w 前递（只留写口）
import sys, re
src, dst, mode = sys.argv[1], sys.argv[2], sys.argv[3]
s = open(src).read()

if mode == "nopair":
    m = re.search(r"    // 两槽设计下队列已不在关键路径[^\n]*\n    wire dual_ok  = .*?!ld_stall;\n", s, re.S)
    if not m:
        m = re.search(r"    wire dual_ok  = .*?!ld_stall;\n", s, re.S)
    assert m, "dual_ok not found"
    s = s[:m.start()] + "    wire dual_ok  = 1'b0;   // HW bisect: pairing off\n" + s[m.end():]
elif mode == "nowrite":
    old = "            if (c1w_valid && (c1w_rd!=0) && !flush_reg) regs[c1w_rd] <= c1w_data;"
    assert old in s, "c1w write port not found"
    s = s.replace(old, "            // HW bisect: lane1 write-back disabled", 1)
elif mode == "nofwd":
    # 把 c1x / c1w 两个前递项从 de_* 与 c1_* 四个操作数选择链里去掉
    for pat in [
        r"        \(c1x_valid && \(c1x_rd==de_rs[12]\)\) \? c1_result :\n",
        r"        \(c1w_valid && \(c1w_rd==de_rs[12]\)\) \? c1w_data :\n",
        r"        \(c1x_valid && \(c1x_rd==c1e_rs[12]\)\) \? c1_result :\n",
        r"        \(c1w_valid && \(c1w_rd==c1e_rs[12]\)\) \? c1w_data :\n",
    ]:
        s = re.sub(pat, "", s)
elif mode == "lane1isolated":
    # lane1 完全隔离：不写回 + 不进任何前递链（结果绝不影响程序）
    # 若这样仍挂 → 问题在"配对/发射结构"（pop 2 / c1 流水 valid / 取指）
    # 若能跑通（与单发同分） → 问题在 lane1 的数据通路（前递或写回）
    old = "            if (c1w_valid && (c1w_rd!=0) && !flush_reg) regs[c1w_rd] <= c1w_data;"
    assert old in s, "c1w write port not found"
    s = s.replace(old, "            // HW bisect: lane1 write-back disabled", 1)
    for pat in [
        r"        \(c1x_valid && \(c1x_rd==de_rs[12]\)\) \? c1_result :\n",
        r"        \(c1w_valid && \(c1w_rd==de_rs[12]\)\) \? c1w_data :\n",
        r"        \(c1x_valid && \(c1x_rd==c1e_rs[12]\)\) \? c1_result :\n",
        r"        \(c1w_valid && \(c1w_rd==c1e_rs[12]\)\) \? c1w_data :\n",
    ]:
        s = re.sub(pat, "", s)
else:
    raise SystemExit("bad mode")

open(dst, "w").write(s)
print("hw bisect mode=%s -> %s" % (mode, dst))
