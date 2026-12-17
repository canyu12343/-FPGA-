p = "/root/q7/vsrc/cpu_p200s1.v"
lines = open(p).read().split("\n")
for i, l in enumerate(lines):
    if "q_next =" in l and "do_pop" in l:
        lines[i] = "    wire [3:0] q_next = {1'b0, q_cnt} + (rsp_expect ? 4'd1 : 4'd0) - (do_pop ? (dual_ok ? 4'd2 : 4'd1) : 4'd0);"
        print("fixed q_next")
open(p, "w").write("\n".join(lines))
