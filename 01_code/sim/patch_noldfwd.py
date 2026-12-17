p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

# 1) remove the load-response fast forwarding source
old = """    wire ld_fwd = ld_rsp && em_mem_ren && (em_rd != 0);
    wire [31:0] de_rs1_fwd = (de_rs1==0) ? 32'b0 :
        (ld_fwd && (em_rd==de_rs1)) ? ld_ext :
        (e1_can_fwd && (e1_rd==de_rs1)) ? ex_wb_value :"""
new = """    wire [31:0] de_rs1_fwd = (de_rs1==0) ? 32'b0 :
        (e1_can_fwd && (e1_rd==de_rs1)) ? ex_wb_value :"""
assert old in s, "rs1 fwd"
s = s.replace(old, new, 1)

old = """    wire [31:0] de_rs2_fwd = (de_rs2==0) ? 32'b0 :
        (ld_fwd && (em_rd==de_rs2)) ? ld_ext :
        (e1_can_fwd && (e1_rd==de_rs2)) ? ex_wb_value :"""
new = """    wire [31:0] de_rs2_fwd = (de_rs2==0) ? 32'b0 :
        (e1_can_fwd && (e1_rd==de_rs2)) ? ex_wb_value :"""
assert old in s, "rs2 fwd"
s = s.replace(old, new, 1)

# 2) restore the hazard so the consumer waits until the load is in WB
old = """    wire de_haz = (e1_ld && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_ld && !ld_rsp && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd)));"""
new = """    wire de_haz = (e1_ld && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_ld && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd)));"""
assert old in s, "de haz"
s = s.replace(old, new, 1)

# 3) keep mem_stall conservative: freeze while the load is in M1/M2
old = """    wire       ld_rsp      = load_wait && dbus_rsp_valid;
    wire       mem_stall   = (em_is_load && !ld_rsp) || (em_is_store && bus_busy);"""
new = """    wire       ld_rsp      = load_wait && dbus_rsp_valid;
    wire       mem_stall   = em_is_load || (em_is_store && bus_busy);"""
assert old in s, "mem stall"
s = s.replace(old, new, 1)

open(p, "w").write(s)
print("load-response forwarding removed (frequency-first)")
