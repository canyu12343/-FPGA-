import io
p = "/root/q7/vsrc/cpu_m.v"
s = io.open(p).read()
a = "                    div_a0     <= em_a;"
b = a + '\n                    $display("DIVSTART a=%08x b=%08x op=%0d", em_a, em_b, em_aluop);'
assert a in s
s = s.replace(a, b, 1)
c = "                    div_res  <= div_final;"
d = c + '\n                    $display("DIVDONE q=%08x r=%08x res=%08x uns=%b rem=%b", q_nxt, r_nxt, div_final, div_uns, div_is_rem);'
assert c in s
s = s.replace(c, d, 1)
io.open("/root/q7/vsrc/cpu_m_dbg.v", "w").write(s)
print("dbg written")
