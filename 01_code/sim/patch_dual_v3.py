p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    s = s.replace(old, new, 1)

# ---------- 1) lane1 registers ----------
rep("""    reg [31:0] d_inst, d_pc;""",
    """    reg [31:0] d_inst, d_pc;

    // ---- lane1 (dual issue, ALU only): T=ctl, T+1=operands, T+2=ALU, T+2=WB reg ----
    reg        c1e_valid, c1x_valid, c1w_valid;
    reg [4:0]  c1e_rs1, c1e_rs2, c1e_rd, c1e_aluop, c1x_rd, c1x_aluop, c1w_rd;
    reg        c1e_is_i;
    reg [31:0] c1e_imm, c1x_a, c1x_b, c1w_data;""", "decls")

# ---------- 2) lane1 source / decode / pair rules ----------
rep("""    // ---------------- load-use hazard ----------------""",
    """    // ---------------- lane1: dual issue (ALU only) ----------------
    wire [2:0]  q_head1 = q_head + 3'd1;
    wire        c1_qv   = (q_cnt >= 4'd2);
    wire [31:0] c1_inst = q_inst[q_head1];
    wire [6:0]  c1_op   = c1_inst[6:0];
    wire [2:0]  c1_f3   = c1_inst[14:12];
    wire        c1_is_r  = (c1_op == 7'b0110011);
    wire        c1_is_i  = (c1_op == 7'b0010011);
    wire        c1_is_alu = c1_is_r || c1_is_i;
    wire [4:0]  c1_rs1  = c1_inst[19:15];
    wire [4:0]  c1_rs2  = c1_inst[24:20];
    wire [4:0]  c1_rd   = c1_inst[11:7];
    wire [31:0] c1_imm  = {{20{c1_inst[31]}}, c1_inst[31:20]};
    wire [4:0]  c1_aluop = c1_is_i ?
        ((c1_f3==3'b000) ? ALU_ADD : (c1_f3==3'b010) ? ALU_SLT : (c1_f3==3'b011) ? ALU_SLTU :
         (c1_f3==3'b100) ? ALU_XOR : (c1_f3==3'b110) ? ALU_OR  : (c1_f3==3'b111) ? ALU_AND :
         (c1_f3==3'b001) ? ALU_SLL : (c1_inst[30] ? ALU_SRA : ALU_SRL)) :
        ((c1_f3==3'b000) ? (c1_inst[30] ? ALU_SUB : ALU_ADD) : (c1_f3==3'b001) ? ALU_SLL :
         (c1_f3==3'b010) ? ALU_SLT : (c1_f3==3'b011) ? ALU_SLTU : (c1_f3==3'b100) ? ALU_XOR :
         (c1_f3==3'b101) ? (c1_inst[30] ? ALU_SRA : ALU_SRL) : (c1_f3==3'b110) ? ALU_OR : ALU_AND);

    // E1-stage operand select for lane1 (same priority as lane0's de forwarding)
    wire [31:0] c1_rs1_fwd = (c1e_rs1==0) ? 32'b0 :
        (ld_fwd && (em_rd==c1e_rs1)) ? ld_ext :
        (e1_can_fwd && (e1_rd==c1e_rs1)) ? ex_wb_value :
        (c1w_valid && (c1w_rd==c1e_rs1)) ? c1w_data :
        (em_can_fwd && (em_rd==c1e_rs1)) ? em_alu :
        (mw_can_fwd && (mw_rd==c1e_rs1)) ? wb_data : regs[c1e_rs1];
    wire [31:0] c1_rs2_fwd = c1e_is_i ? c1e_imm : ((c1e_rs2==0) ? 32'b0 :
        (ld_fwd && (em_rd==c1e_rs2)) ? ld_ext :
        (e1_can_fwd && (e1_rd==c1e_rs2)) ? ex_wb_value :
        (c1w_valid && (c1w_rd==c1e_rs2)) ? c1w_data :
        (em_can_fwd && (em_rd==c1e_rs2)) ? em_alu :
        (mw_can_fwd && (mw_rd==c1e_rs2)) ? wb_data : regs[c1e_rs2]);

    // lane0 must be a plain ALU; lane1 independent of in-flight loads; WAW excluded
    wire        d_is_alu = (id_opcode == 7'b0110011) || (id_opcode == 7'b0010011);
    wire        c1_waw   = (c1_rd == id_rd);
    wire        c1_haz   = (e1_ld && ((c1_rs1==e1_rd) || (c1_is_r && (c1_rs2==e1_rd)))) ||
                           (em_ld && !ld_rsp && ((c1_rs1==em_rd) || (c1_is_r && (c1_rs2==em_rd))));
    wire        dual_ok  = d_valid && c1_qv && d_is_alu && c1_is_alu &&
                           (c1_rd != 0) && !c1_waw && !c1_haz && !d_haz && !flush_reg;

    // ---------------- load-use hazard ----------------""", "lane1 logic")

# ---------- 3) lane1 ALU on the E2 operands ----------
rep("""    // ---------------- load-use hazard ----------------""",
    """    reg [31:0] c1_result;
    always @* begin
        case (c1x_aluop)
          ALU_ADD: c1_result = c1x_a + c1x_b;
          ALU_SUB: c1_result = c1x_a - c1x_b;
          ALU_AND: c1_result = c1x_a & c1x_b;
          ALU_OR:  c1_result = c1x_a | c1x_b;
          ALU_XOR: c1_result = c1x_a ^ c1x_b;
          ALU_SLL: c1_result = c1x_a << c1x_b[4:0];
          ALU_SRL: c1_result = c1x_a >> c1x_b[4:0];
          ALU_SRA: c1_result = $signed(c1x_a) >>> c1x_b[4:0];
          ALU_SLT: c1_result = ($signed(c1x_a) < $signed(c1x_b)) ? 32'd1 : 32'd0;
          ALU_SLTU:c1_result = (c1x_a < c1x_b) ? 32'd1 : 32'd0;
          default: c1_result = 32'b0;
        endcase
    end

    // ---------------- load-use hazard ----------------""", "c1 alu")

# ---------- 4) queue pops two on a pair ----------
rep("""                    d_valid <= 1'b1;
                    q_head <= q_head + 2'd1;""",
    """                    d_valid <= 1'b1;
                    q_head <= q_head + (dual_ok ? 2'd2 : 2'd1);""", "pop")

# ---------- 5) q_next accounts for the pair ----------
old_q = "    wire [3:0] q_next = {1'b0, q_cnt} + (rsp_expect ? 4'd1 : 4'd0) - (do_pop ? 4'd1 : 4'd0);"
new_q = "    wire [3:0] q_next = {1'b0, q_cnt} + (rsp_expect ? 4'd1 : 4'd0) - (do_pop ? (dual_ok ? 4'd2 : 4'd1) : 4'd0);"
rep(old_q, new_q, "q_next")

# ---------- 6) three-stage lane1 pipeline ----------
rep("""            // pc on registered redirect""",
    """            // ---- lane1 (dual issue): ctl -> operands -> ALU/WB ----
            if (rst) begin
                c1e_valid <= 1'b0; c1x_valid <= 1'b0; c1w_valid <= 1'b0;
                c1e_rs1 <= 0; c1e_rs2 <= 0; c1e_rd <= 0; c1e_is_i <= 0;
                c1e_imm <= 0; c1e_aluop <= 0; c1x_rd <= 0; c1x_aluop <= 0;
                c1x_a <= 0; c1x_b <= 0; c1w_rd <= 0; c1w_data <= 0;
            end else begin
                if (flush_reg || mem_stall || ld_stall) begin
                    c1e_valid <= 1'b0;
                    c1x_valid <= 1'b0;
                    c1w_valid <= 1'b0;
                end else begin
                    c1e_valid <= dual_ok;
                    c1x_valid <= c1e_valid;
                    c1w_valid <= c1x_valid;
                end
                c1e_rs1   <= c1_rs1;
                c1e_rs2   <= c1_rs2;
                c1e_rd    <= c1_rd;
                c1e_is_i  <= c1_is_i;
                c1e_imm   <= c1_imm;
                c1e_aluop <= c1_aluop;
                c1x_a     <= c1_rs1_fwd;
                c1x_b     <= c1_rs2_fwd;
                c1x_rd    <= c1e_rd;
                c1x_aluop <= c1e_aluop;
                c1w_rd    <= c1x_rd;
                c1w_data  <= c1_result;
            end

            // pc on registered redirect""", "lane1 regs")

# ---------- 7) second write port ----------
rep("""            if (mw_valid && mw_reg_we && (mw_rd!=0)) regs[mw_rd] <= wb_data;""",
    """            if (mw_valid && mw_reg_we && (mw_rd!=0)) regs[mw_rd] <= wb_data;
            if (c1w_valid && (c1w_rd!=0) && !flush_reg && !trap && !do_mret) regs[c1w_rd] <= c1w_data;""", "wb2")

open(p, "w").write(s)
print("dual-issue v3 applied")
