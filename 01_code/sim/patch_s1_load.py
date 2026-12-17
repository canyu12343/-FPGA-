p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

ldblk = """    reg [7:0]  ld_byte;
    reg [15:0] ld_half;
    reg [31:0] ld_ext;
    always @* begin
        case (em_alu[1:0])
          2'd0: ld_byte = dbus_rsp_rdata[7:0];
          2'd1: ld_byte = dbus_rsp_rdata[15:8];
          2'd2: ld_byte = dbus_rsp_rdata[23:16];
          default: ld_byte = dbus_rsp_rdata[31:24];
        endcase
        ld_half = em_alu[1] ? dbus_rsp_rdata[31:16] : dbus_rsp_rdata[15:0];
        case (em_funct3)
          3'b000: ld_ext = {{24{ld_byte[7]}}, ld_byte};
          3'b001: ld_ext = {{16{ld_half[15]}}, ld_half};
          3'b010: ld_ext = dbus_rsp_rdata;
          3'b100: ld_ext = {24'b0, ld_byte};
          3'b101: ld_ext = {16'b0, ld_half};
          default: ld_ext = 32'b0;
        endcase
    end

"""
assert ldblk in s
s = s.replace(ldblk, "", 1)
anchor = "    // ---------------- E1 forwarding ----------------"
assert anchor in s
s = s.replace(anchor, ldblk + anchor, 1)

old = "    wire       mem_stall   = load_wait || em_is_load || (em_is_store && bus_busy);"
new = """    wire       ld_rsp      = load_wait && dbus_rsp_valid;
    wire       mem_stall   = (em_is_load && !ld_rsp) || (em_is_store && bus_busy);"""
assert old in s
s = s.replace(old, new, 1)

old = """    wire de_haz = (e1_ld && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_ld && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd)));
    wire d_haz  = (de_ld && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_ld && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd))) ||
                  (em_ld && ((id_uses_rs1 && id_rs1==em_rd) || (id_uses_rs2 && id_rs2==em_rd)));"""
new = """    wire de_haz = (e1_ld && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_ld && !ld_rsp && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd)));
    wire d_haz  = (de_ld && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_ld && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd)));"""
assert old in s
s = s.replace(old, new, 1)

old = """    wire [31:0] de_rs1_fwd = (de_rs1==0) ? 32'b0 :
        (e1_can_fwd && (e1_rd==de_rs1)) ? ex_wb_value :
        (em_can_fwd && (em_rd==de_rs1)) ? em_alu :
        (mw_can_fwd && (mw_rd==de_rs1)) ? wb_data : de_rs1_val;
    wire [31:0] de_rs2_fwd = (de_rs2==0) ? 32'b0 :
        (e1_can_fwd && (e1_rd==de_rs2)) ? ex_wb_value :
        (em_can_fwd && (em_rd==de_rs2)) ? em_alu :
        (mw_can_fwd && (mw_rd==de_rs2)) ? wb_data : de_rs2_val;"""
new = """    wire ld_fwd = ld_rsp && em_mem_ren && (em_rd != 0);
    wire [31:0] de_rs1_fwd = (de_rs1==0) ? 32'b0 :
        (ld_fwd && (em_rd==de_rs1)) ? ld_ext :
        (e1_can_fwd && (e1_rd==de_rs1)) ? ex_wb_value :
        (em_can_fwd && (em_rd==de_rs1)) ? em_alu :
        (mw_can_fwd && (mw_rd==de_rs1)) ? wb_data : de_rs1_val;
    wire [31:0] de_rs2_fwd = (de_rs2==0) ? 32'b0 :
        (ld_fwd && (em_rd==de_rs2)) ? ld_ext :
        (e1_can_fwd && (e1_rd==de_rs2)) ? ex_wb_value :
        (em_can_fwd && (em_rd==de_rs2)) ? em_alu :
        (mw_can_fwd && (mw_rd==de_rs2)) ? wb_data : de_rs2_val;"""
assert old in s
s = s.replace(old, new, 1)

open(p, "w").write(s)
print("load-use forwarding patch done")
