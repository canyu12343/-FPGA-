import sys

p = "/root/q7/vsrc/cpu_core_p200_m1.v"
s = open(p).read()

def rep(old, new, cnt=1):
    global s
    assert old in s, "NOT FOUND: " + old[:80]
    s = s.replace(old, new, cnt)

# ---- 1) ctl_decode function (insert after wb_data) ----
anchor = """    wire [31:0] wb_data = (memwb_wb_src==WB_MEM) ? memwb_load :
                          (memwb_wb_src==WB_PC4) ? memwb_pc4 :
                          (memwb_wb_src==WB_IMM) ? memwb_imm : memwb_alu;
"""
func = anchor + """
    // ------------------------------------------------------------------
    // 取指时预译码的 16 位控制字（入队时算好，ID 级直接用寄存器输出）
    //   [0] reg_we [1] mem_we [2] mem_ren [3] is_r [4] is_i
    //   [5] is_load [6] is_store [7] is_branch [8] is_jal [9] is_jalr
    //   [10] is_ctrl [11] legal_alu [12] legal_mem
    //   [13] uses_rs1 [14] uses_rs2 [15] ok_c0(可作通道0)
    // ------------------------------------------------------------------
    function [15:0] ctl_decode;
        input [31:0] inst;
        reg [6:0] op;
        reg [2:0] f3;
        reg [6:0] f7;
        begin
            op = inst[6:0];
            f3 = inst[14:12];
            f7 = inst[31:25];
            ctl_decode = 16'b0;
            case (op)
              7'b0110011: begin
                  ctl_decode[0]  = 1'b1;
                  ctl_decode[3]  = 1'b1;
                  ctl_decode[13] = 1'b1;
                  ctl_decode[14] = 1'b1;
                  ctl_decode[11] = (f3==3'b000 && (f7==7'b0000000 || f7==7'b0100000)) ||
                                   (f3==3'b101 && (f7==7'b0000000 || f7==7'b0100000)) ||
                                   (f3!=3'b000 && f3!=3'b101 && f7==7'b0000000);
              end
              7'b0010011: begin
                  ctl_decode[0]  = 1'b1;
                  ctl_decode[4]  = 1'b1;
                  ctl_decode[13] = 1'b1;
                  ctl_decode[11] = ((f3==3'b001 || f3==3'b101) ?
                                    (f7==7'b0000000 || f7==7'b0100000) : 1'b1);
              end
              7'b0000011: begin
                  ctl_decode[0]  = 1'b1;
                  ctl_decode[2]  = 1'b1;
                  ctl_decode[5]  = 1'b1;
                  ctl_decode[13] = 1'b1;
                  ctl_decode[12] = (f3==3'b000 || f3==3'b001 || f3==3'b010 ||
                                    f3==3'b100 || f3==3'b101);
              end
              7'b0100011: begin
                  ctl_decode[1]  = 1'b1;
                  ctl_decode[6]  = 1'b1;
                  ctl_decode[13] = 1'b1;
                  ctl_decode[14] = 1'b1;
                  ctl_decode[12] = (f3==3'b000 || f3==3'b001 || f3==3'b010);
              end
              7'b1100011: begin
                  ctl_decode[7]  = 1'b1;
                  ctl_decode[13] = 1'b1;
                  ctl_decode[14] = 1'b1;
              end
              7'b1101111: begin
                  ctl_decode[0]  = 1'b1;
                  ctl_decode[8]  = 1'b1;
              end
              7'b1100111: begin
                  ctl_decode[0]  = 1'b1;
                  ctl_decode[9]  = 1'b1;
                  ctl_decode[13] = 1'b1;
              end
              default: ;
            endcase
            ctl_decode[10] = ctl_decode[7] | ctl_decode[8] | ctl_decode[9];
            ctl_decode[15] = ctl_decode[3] | ctl_decode[4] | ctl_decode[5] |
                             ctl_decode[6] | ctl_decode[7] | ctl_decode[8] |
                             ctl_decode[9];
        end
    endfunction
"""
rep(anchor, func)

# ---- 2) queue ctl array / ifid_ctl ----
rep("    reg        q_ptk  [0:7];", "    reg        q_ptk  [0:7];\n    reg [15:0]  q_ctl  [0:7];")
rep("    reg [31:0] ifid_pc, ifid_pc4, ifid_inst;",
    "    reg [31:0] ifid_pc, ifid_pc4, ifid_inst;\n    reg [15:0] ifid_ctl;")
rep("            ifid_pc<=0; ifid_pc4<=0; ifid_inst<=0; ifid_valid<=0;",
    "            ifid_pc<=0; ifid_pc4<=0; ifid_inst<=0; ifid_valid<=0; ifid_ctl<=0;")

# ---- 3) push/pop ctl ----
rep("""                if (do_push) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;""",
    """                if (do_push) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_ctl[q_tail]  <= ctl_decode((req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata);""")
rep("""                if (do_push && !req_single_r) begin
                    q_inst[q_tail + 2'd1] <= ((req_pc_r + 32'd4) >= 32'h0000_8000) ? 32'h00000013 : ibus1_rsp_rdata;""",
    """                if (do_push && !req_single_r) begin
                    q_inst[q_tail + 2'd1] <= ((req_pc_r + 32'd4) >= 32'h0000_8000) ? 32'h00000013 : ibus1_rsp_rdata;
                    q_ctl[q_tail + 2'd1]  <= ctl_decode(((req_pc_r + 32'd4) >= 32'h0000_8000) ? 32'h00000013 : ibus1_rsp_rdata);""")
rep("                        ifid_inst <= q_inst[q_head + 2'd1];",
    "                        ifid_inst <= q_inst[q_head + 2'd1];\n                        ifid_ctl  <= q_ctl[q_head + 2'd1];")
rep("                        ifid_inst <= q_inst[q_head];",
    "                        ifid_inst <= q_inst[q_head];\n                        ifid_ctl  <= q_ctl[q_head];")

# ---- 4) pairing conditions use ctl ----
rep("    wire c1_is_alu = c1_is_r || c1_is_i;",
    "    wire [15:0] c1_ctl = q_ctl[q_head];\n    wire c1_is_alu = c1_ctl[3] || c1_ctl[4];")
old_legal = """    wire c1_legal = c1_is_r ?
        ((c1_f3==3'b000 && (c1_f7==7'b0000000 || c1_f7==7'b0100000)) ||
         (c1_f3==3'b101 && (c1_f7==7'b0000000 || c1_f7==7'b0100000)) ||
         (c1_f3!=3'b000 && c1_f3!=3'b101 && c1_f7==7'b0000000)) :
        ((c1_f3==3'b001 || c1_f3==3'b101) ? (c1_f7==7'b0000000 || c1_f7==7'b0100000) : 1'b1);"""
rep(old_legal, "    wire c1_legal = c1_ctl[11];")
rep("    wire c1_uses_rs2 = c1_is_r;", "    wire c1_uses_rs2 = c1_ctl[14];")
rep("    wire c1_raw0 = (id_reg_we && id_rd!=0) &&", "    wire c1_raw0 = (ifid_ctl[0] && id_rd!=0) &&")
rep("""                   (id_opcode == 7'b0110011 || id_opcode == 7'b0010011 || id_opcode == 7'b0000011 || id_opcode == 7'b0100011 || id_opcode == 7'b1100011 || id_opcode == 7'b1101111 || id_opcode == 7'b1100111) &&""",
    "                   ifid_ctl[15] &&")
rep("""    wire        c1_mem_legal = c1_is_load ?
        (c1_f3==3'b000 || c1_f3==3'b001 || c1_f3==3'b010 || c1_f3==3'b100 || c1_f3==3'b101) :
        (c1_is_store && (c1_f3==3'b000 || c1_f3==3'b001 || c1_f3==3'b010));""",
    "    wire        c1_mem_legal = c1_ctl[12];")
rep("    wire        id_is_alu   = (id_opcode == 7'b0110011) || (id_opcode == 7'b0010011);",
    "    wire        id_is_alu   = ifid_ctl[3] || ifid_ctl[4];")
rep("    wire id_is_ctrl = (id_opcode == 7'b1100011) || (id_opcode == 7'b1101111) || (id_opcode == 7'b1100111);",
    "    wire id_is_ctrl = ifid_ctl[10];")
rep("    wire c1_uses_rs2_m = c1_is_r || c1_is_store;", "    wire c1_uses_rs2_m = c1_ctl[14];")
rep("    wire c1_mem_raw = id_reg_we && (id_rd != 5'd0) &&", "    wire c1_mem_raw = ifid_ctl[0] && (id_rd != 5'd0) &&")

# ---- 5) load_use_stall uses ctl flags ----
old_lus = """    wire load_use_stall0 = idex_valid && idex_mem_ren && (idex_rd!=0) && ifid_valid &&
                           (((id_rs1==idex_rd) && (id_opcode!=7'b0110111) && (id_opcode!=7'b0010111)) ||
                            ((id_rs2==idex_rd) && (id_opcode==7'b0110011 || id_opcode==7'b0100011 || id_opcode==7'b1100011)));"""
new_lus = """    wire load_use_stall0 = idex_valid && idex_mem_ren && (idex_rd!=0) && ifid_valid &&
                           (((id_rs1==idex_rd) && ifid_ctl[13]) ||
                            ((id_rs2==idex_rd) && ifid_ctl[14]));"""
rep(old_lus, new_lus)

# ---- 6) idex latch control from ctl ----
rep("                    idex_reg_we <= id_reg_we;", "                    idex_reg_we <= ifid_ctl[0];")
rep("                    idex_mem_we <= id_mem_we;", "                    idex_mem_we <= ifid_ctl[1];")
rep("                    idex_mem_ren <= id_mem_ren;", "                    idex_mem_ren <= ifid_ctl[2];")

open(p, "w").write(s)
print("patched m3 pre-decode")
