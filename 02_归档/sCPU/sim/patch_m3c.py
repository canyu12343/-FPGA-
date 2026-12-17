import sys
p = "/root/q7/vsrc/cpu_core_p200_m1.v"
s = open(p).read()
old = """              7'b0110111, 7'b0010111: begin
                  // LUI / AUIPC 只写 rd，不读寄存器
                  ctl_decode[0]  = 1'b1;
              end
              default: ;"""
new = """              7'b0110111, 7'b0010111: begin
                  // LUI / AUIPC 只写 rd，不读寄存器
                  ctl_decode[0]  = 1'b1;
              end
              7'b1110011: begin
                  // CSR 指令（funct3!=0）会写 rd；rs1 参与依赖检查
                  if (f3 != 3'b000) ctl_decode[0] = 1'b1;
                  ctl_decode[13] = 1'b1;
              end
              default: ;"""
assert old in s
open(p, "w").write(s.replace(old, new, 1))
print("patched SYSTEM/CSR ctl")
