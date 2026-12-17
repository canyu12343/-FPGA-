import io
p = "/root/q7/vsrc/cpu_m.v"
s = io.open(p).read()
a = """                div_cnt <= div_cnt - 6'd1;"""
b = """                div_cnt <= div_cnt - 6'd1;
                $display("DIVSTEP cnt=%0d q=%08x r=%08x d=%08x ge=%b", div_cnt, div_q, div_r, div_d, dr_ge);"""
assert a in s
s = s.replace(a, b, 1)
io.open("/root/q7/vsrc/cpu_m_dbg.v", "w").write(s)
print("dbg2 written")
