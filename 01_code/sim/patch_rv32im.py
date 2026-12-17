#!/usr/bin/env python3
# rv32im: add the M extension (mul/mulh/mulhsu/mulhu/div/divu/rem/remu) on the single-issue core
#
# Design:
#   - one unsigned 32x32 multiplier (infers DSP blocks) + sign corrections for
#     mulh / mulhsu (mulh = mulhu - (a<0 ? b : 0) - (b<0 ? a : 0)); MUL is combinational.
#   - divider: 32-cycle restoring shift/subtract, executed in the M1 stage while the
#     pipeline is held (mem_stall extended). Handles b==0 and INT_MIN/-1 per the spec.
#   - a new pipeline flag id_div -> de_div -> e1_div -> em_div marks div/rem ops.
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) ALU op codes ----------------
rep("""    localparam [4:0] ALU_ADD=5'd0, ALU_SUB=5'd1, ALU_AND=5'd2, ALU_OR=5'd3,
                     ALU_XOR=5'd4, ALU_SLL=5'd5, ALU_SRL=5'd6, ALU_SRA=5'd7,
                     ALU_SLT=5'd8, ALU_SLTU=5'd9;""",
    """    localparam [4:0] ALU_ADD=5'd0, ALU_SUB=5'd1, ALU_AND=5'd2, ALU_OR=5'd3,
                     ALU_XOR=5'd4, ALU_SLL=5'd5, ALU_SRL=5'd6, ALU_SRA=5'd7,
                     ALU_SLT=5'd8, ALU_SLTU=5'd9,
                     ALU_MUL=5'd10, ALU_MULH=5'd11, ALU_MULHSU=5'd12, ALU_MULHU=5'd13,
                     ALU_DIV=5'd14, ALU_DIVU=5'd15, ALU_REM=5'd16, ALU_REMU=5'd17;""",
    "alu ops")

# ---------------- 2) pipeline flags ----------------
rep("""    reg [4:0]  e1_aluop;""",
    """    reg [4:0]  e1_aluop;
    reg        e1_div;""", "e1_div decl")
rep("""    reg        em_reg_we, em_mem_we, em_mem_ren;""",
    """    reg        em_reg_we, em_mem_we, em_mem_ren;
    reg        em_div;""", "em_div decl")
rep("""    reg [4:0]  de_aluop;""",
    """    reg [4:0]  de_aluop;
    reg        de_div;""", "de_div decl")
rep("""    reg [4:0] id_aluop;""",
    """    reg [4:0] id_aluop;
    reg       id_div;""", "id_div decl")

# ---------------- 3) multiplier + ALU cases ----------------
rep("""    // ---------------- ALU result (EX2, combinational) ----------------
    reg [31:0] ex_result;
    always @* begin
        case (e1_aluop)""",
    """    // ---------------- RV32IM multiply (one unsigned 32x32 multiplier + corrections) ----
    wire [63:0] mul_uu = {32'b0, e1_a} * {32'b0, e1_b};
    wire        mul_an = e1_a[31];
    wire        mul_bn = e1_b[31];
    // signed product = unsigned product - 2^32*(a<0 ? b : 0) - 2^32*(b<0 ? a : 0)
    // so the correction only touches the HIGH word.
    wire [31:0] mul_hi_ss = mul_uu[63:32] - (mul_an ? e1_b : 32'b0) - (mul_bn ? e1_a : 32'b0);
    wire [31:0] mul_hi_su = mul_uu[63:32] - (mul_an ? e1_b : 32'b0);

    // ---------------- ALU result (EX2, combinational) ----------------
    reg [31:0] ex_result;
    always @* begin
        case (e1_aluop)""", "mul wires")
rep("""          ALU_SLTU:ex_result = (e1_a < e1_b) ? 32'd1 : 32'd0;
          default: ex_result = 32'b0;""",
    """          ALU_SLTU:ex_result = (e1_a < e1_b) ? 32'd1 : 32'd0;
          ALU_MUL:    ex_result = mul_uu[31:0];
          ALU_MULH:   ex_result = mul_hi_ss;
          ALU_MULHSU: ex_result = mul_hi_su;
          ALU_MULHU:  ex_result = mul_uu[63:32];
          ALU_DIV, ALU_DIVU, ALU_REM, ALU_REMU: ex_result = 32'b0; // filled in by the divider
          default: ex_result = 32'b0;""", "alu mul cases")

# ---------------- 4) decode ----------------
rep("""    always @* begin
        id_reg_we=1'b0; id_mem_we=1'b0; id_mem_ren=1'b0; id_alu_src=1'b0; id_alu_a_pc=1'b0;
        id_uses_rs1=1'b0; id_uses_rs2=1'b0;
        id_wb_src=WB_ALU; id_aluop=ALU_ADD;""",
    """    always @* begin
        id_reg_we=1'b0; id_mem_we=1'b0; id_mem_ren=1'b0; id_alu_src=1'b0; id_alu_a_pc=1'b0;
        id_uses_rs1=1'b0; id_uses_rs2=1'b0; id_div=1'b0;
        id_wb_src=WB_ALU; id_aluop=ALU_ADD;""", "decode defaults")
rep("""          7'b0110011: begin
            id_reg_we=1'b1; id_uses_rs1=1'b1; id_uses_rs2=1'b1;
            case (id_funct3)
              3'b000: id_aluop=(id_funct7==7'b0100000)?ALU_SUB:ALU_ADD;
              3'b001: id_aluop=ALU_SLL;
              3'b010: id_aluop=ALU_SLT;
              3'b011: id_aluop=ALU_SLTU;
              3'b100: id_aluop=ALU_XOR;
              3'b101: id_aluop=(id_funct7==7'b0100000)?ALU_SRA:ALU_SRL;
              3'b110: id_aluop=ALU_OR;
              3'b111: id_aluop=ALU_AND;
            endcase
          end""",
    """          7'b0110011: begin
            id_reg_we=1'b1; id_uses_rs1=1'b1; id_uses_rs2=1'b1;
            if (id_funct7 == 7'b0000001) begin
              // ---- RV32M ----
              id_div = id_funct3[2];
              case (id_funct3)
                3'b000: id_aluop=ALU_MUL;
                3'b001: id_aluop=ALU_MULH;
                3'b010: id_aluop=ALU_MULHSU;
                3'b011: id_aluop=ALU_MULHU;
                3'b100: id_aluop=ALU_DIV;
                3'b101: id_aluop=ALU_DIVU;
                3'b110: id_aluop=ALU_REM;
                3'b111: id_aluop=ALU_REMU;
              endcase
            end else begin
              case (id_funct3)
                3'b000: id_aluop=(id_funct7==7'b0100000)?ALU_SUB:ALU_ADD;
                3'b001: id_aluop=ALU_SLL;
                3'b010: id_aluop=ALU_SLT;
                3'b011: id_aluop=ALU_SLTU;
                3'b100: id_aluop=ALU_XOR;
                3'b101: id_aluop=(id_funct7==7'b0100000)?ALU_SRA:ALU_SRL;
                3'b110: id_aluop=ALU_OR;
                3'b111: id_aluop=ALU_AND;
              endcase
            end
          end""", "decode M")

# ---------------- 5) divider ----------------
rep("""    // ---------------- memory control ----------------
    reg        bus_busy;
    reg        load_wait;""",
    """    // ---------------- RV32IM divide (32-cycle restoring, occupies M1) ----------------
    reg        div_busy, div_done;
    reg [5:0]  div_cnt;
    reg [31:0] div_q, div_d;
    reg [32:0] div_r;
    reg [31:0] div_res;
    reg        div_is_rem, div_uns, div_sqn, div_sqr, div_zero, div_ovf;
    reg [31:0] div_a0;
    wire       em_div_op = em_valid && em_div;
    wire [32:0] dr_sh = {div_r[31:0], div_q[31]};
    wire        dr_ge = (dr_sh >= {1'b0, div_d});
    wire [31:0] q_nxt = {div_q[30:0], dr_ge};
    wire [31:0] r_nxt = dr_ge ? (dr_sh[31:0] - div_d) : dr_sh[31:0];
    wire [31:0] q_fin = div_sqn ? (~q_nxt + 32'd1) : q_nxt;
    wire [31:0] r_fin = div_sqr ? (~r_nxt + 32'd1) : r_nxt;
    // start values must be combinational: div_uns/div_is_rem are registers and would
    // still hold the PREVIOUS divide's flags at the start cycle (NBA read-before-write).
    wire        st_uns = (em_aluop == ALU_DIVU) || (em_aluop == ALU_REMU);
    wire        st_rem = (em_aluop == ALU_REM)  || (em_aluop == ALU_REMU);
    wire [31:0] st_a = st_uns ? em_a : (em_a[31] ? (~em_a + 32'd1) : em_a);
    wire [31:0] st_b = st_uns ? em_b : (em_b[31] ? (~em_b + 32'd1) : em_b);
    wire [31:0] div_final = div_zero ? (div_is_rem ? div_a0 : 32'hFFFFFFFF) :
                            div_ovf  ? (div_is_rem ? 32'd0  : 32'h80000000) :
                            div_is_rem ? (div_uns ? r_nxt : r_fin) :
                                         (div_uns ? q_nxt : q_fin);

    // ---------------- memory control ----------------
    reg        bus_busy;
    reg        load_wait;""", "div decls")
rep("    wire       mem_stall   = (em_is_load && !ld_rsp) || (em_is_store && bus_busy);",
    """    wire       div_stall   = em_div_op && !div_done;
    wire       mem_stall   = (em_is_load && !ld_rsp) || (em_is_store && bus_busy) || div_stall;""",
    "mem_stall div")

# ---------------- 6) MEM stage: run the divider ----------------
rep("""            // ---- MEM stage ----
            if (load_wait) begin""",
    """            // ---- RV32IM divider: 32 restoring steps ----
            if (div_busy) begin
                div_r   <= dr_ge ? {1'b0, (dr_sh[31:0] - div_d)} : dr_sh;
                div_q   <= q_nxt;
                div_cnt <= div_cnt - 6'd1;
                if (div_cnt == 6'd1) begin
                    div_busy <= 1'b0;
                    div_done <= 1'b1;
                    div_res  <= div_final;
                end
            end

            // ---- MEM stage ----
            if (em_div_op && div_done) begin
                // divider finished: write the result back as an ALU result
                mw_valid  <= em_valid;
                mw_alu    <= div_res;
                mw_load   <= 32'b0;
                mw_pc4    <= em_pc4;
                mw_imm    <= em_imm;
                mw_rd     <= em_rd;
                mw_reg_we <= em_reg_we;
                mw_wb_src <= em_wb_src;
                em_valid  <= 1'b0;
                div_done  <= 1'b0;
            end else if (em_div_op) begin
                // start the division (operands are stable while the pipeline is held)
                if (!div_busy) begin
                    div_busy <= 1'b1;
                    div_cnt  <= 6'd32;
                    div_q    <= div_uns ? e1_a : (e1_a[31] ? (~e1_a + 32'd1) : e1_a);
                    div_r    <= 33'b0;
                    div_d    <= div_uns ? e1_b : (e1_b[31] ? (~e1_b + 32'd1) : e1_b);
                    div_is_rem <= (e1_aluop == ALU_REM) || (e1_aluop == ALU_REMU);
                    div_uns    <= (e1_aluop == ALU_DIVU) || (e1_aluop == ALU_REMU);
                    div_sqn    <= e1_a[31] ^ e1_b[31];
                    div_sqr    <= e1_a[31];
                    div_zero   <= (e1_b == 32'b0);
                    div_ovf    <= (e1_a == 32'h80000000) && (e1_b == 32'hFFFFFFFF);
                    div_a0     <= e1_a;
                end
            end else if (load_wait) begin""", "mem div")

# ---------------- 7) pipeline plumbing for the div flag ----------------
rep("                de_aluop <= id_aluop;", "                de_aluop <= id_aluop;\n                de_div   <= id_div;", "plumb de_div")
s = s.replace("                e1_aluop <= de_aluop;", "                e1_aluop <= de_aluop;\n                e1_div   <= de_div;")   # both advance paths
s = s.replace("                em_wb_src<= e1_wb_src;", "                em_wb_src<= e1_wb_src;\n                em_div   <= e1_div;")   # all advance paths

# ---------------- 8) reset ----------------
rep("            em_valid<=0; em_alu<=0; em_store_data<=0; em_pc4<=0; em_imm<=0; em_rd<=0;",
    "            em_valid<=0; em_alu<=0; em_store_data<=0; em_pc4<=0; em_imm<=0; em_rd<=0;\n"
    "            de_div<=0; e1_div<=0; em_div<=0;\n"
    "            div_busy<=0; div_done<=0; div_cnt<=0; div_q<=0; div_r<=0; div_d<=0; div_res<=0;\n"
    "            div_is_rem<=0; div_uns<=0; div_sqn<=0; div_sqr<=0; div_zero<=0; div_ovf<=0; div_a0<=0;",
    "reset div")




# ---------------- 9) legal instruction set: allow funct7=0000001 (RV32M) ----------------
rep("""        (id_opcode == 7'b0110011 && ((id_funct7 == 7'b0000000) ||
                                     (id_funct7 == 7'b0100000 && (id_funct3 == 3'b000 || id_funct3 == 3'b101)))) ||""",
    """        (id_opcode == 7'b0110011 && ((id_funct7 == 7'b0000000) ||
                                     (id_funct7 == 7'b0000001) ||
                                     (id_funct7 == 7'b0100000 && (id_funct3 == 3'b000 || id_funct3 == 3'b101)))) ||""",
    "legal M")

# ---------------- 10) carry divider operands into M1 ----------------
rep("""    reg        em_reg_we, em_mem_we, em_mem_ren;
    reg        em_div;""",
    """    reg        em_reg_we, em_mem_we, em_mem_ren;
    reg        em_div;
    reg [31:0] em_a, em_b;          // divider operands carried into M1
    reg [4:0]  em_aluop;""", "em operands decl")

# every pipeline advance that writes em_alu must carry the operands too
OLD_EM = "                em_alu   <= ex_wb_value;"
NEW_EM = ("                em_alu   <= ex_wb_value;\n"
          "                em_a     <= e1_a;\n"
          "                em_b     <= e1_b;\n"
          "                em_aluop <= e1_aluop;")
assert s.count(OLD_EM) == 3, s.count(OLD_EM)
s = s.replace(OLD_EM, NEW_EM)

# divider start: use the EM-stage operands / aluop
for _a, _b in [
    ("div_q    <= div_uns ? e1_a : (e1_a[31] ? (~e1_a + 32'd1) : e1_a);",
     "div_q    <= st_a;"),
    ("div_d    <= div_uns ? e1_b : (e1_b[31] ? (~e1_b + 32'd1) : e1_b);",
     "div_d    <= st_b;"),
    ("div_is_rem <= (e1_aluop == ALU_REM) || (e1_aluop == ALU_REMU);",
     "div_is_rem <= st_rem;"),
    ("div_uns    <= (e1_aluop == ALU_DIVU) || (e1_aluop == ALU_REMU);",
     "div_uns    <= st_uns;"),
    ("div_sqn    <= e1_a[31] ^ e1_b[31];", "div_sqn    <= em_a[31] ^ em_b[31];"),
    ("div_sqr    <= e1_a[31];", "div_sqr    <= em_a[31];"),
    ("div_zero   <= (e1_b == 32'b0);", "div_zero   <= (em_b == 32'b0);"),
    ("div_ovf    <= (e1_a == 32'h80000000) && (e1_b == 32'hFFFFFFFF);",
     "div_ovf    <= (em_a == 32'h80000000) && (em_b == 32'hFFFFFFFF);"),
    ("div_a0     <= e1_a;", "div_a0     <= em_a;"),
]:
    assert _a in s, _a
    s = s.replace(_a, _b)

# reset the new regs
_a = "            div_is_rem<=0; div_uns<=0; div_sqn<=0; div_sqr<=0; div_zero<=0; div_ovf<=0; div_a0<=0;"
assert _a in s
s = s.replace(_a, _a + "\n            em_a<=0; em_b<=0; em_aluop<=0;", 1)



# ---------------- 11) div/rem behave like a load for hazard purposes ----------------
rep("""    wire de_haz = (e1_ld && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_ld && !ld_rsp && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd)));
    wire d_haz  = (de_ld && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_ld && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd)));""",
    """    // a divide keeps its destination busy while it runs, exactly like a load
    wire e1_dv = e1_valid && e1_div;
    wire em_dv = em_valid && em_div;
    wire de_dv = de_valid && de_div;
    wire de_haz = (e1_ld && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_ld && !ld_rsp && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd))) ||
                  (e1_dv && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_dv && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd)));
    wire d_haz  = (de_ld && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_ld && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd))) ||
                  (de_dv && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_dv && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd)));""",
    "div hazards")


# ---------------- 12) move the multiply out of EX2: 2-cycle M1 op ----------------
# A 32x32 DSP cascade plus the sign correction does not fit in the EX2 stage (15.6ns),
# so MUL/MULH* run as a 2-cycle multi-cycle op in M1 (like DIV, only shorter):
#   cycle 1: mul_p <= em_a * em_b      (DSP cascade registered)
#   cycle 2: mw_alu <= select(mul_p) with the high-half sign corrections
rep("""          ALU_MUL:    ex_result = mul_uu[31:0];
          ALU_MULH:   ex_result = mul_hi_ss;
          ALU_MULHSU: ex_result = mul_hi_su;
          ALU_MULHU:  ex_result = mul_uu[63:32];""",
    """          ALU_MUL, ALU_MULH, ALU_MULHSU, ALU_MULHU: ex_result = 32'b0; // done in M1""",
    "ex2 mul off")

# the EX2 multiply wires are no longer used
rep("""    // ---------------- RV32IM multiply (one unsigned 32x32 multiplier + corrections) ----
    wire [63:0] mul_uu = {32'b0, e1_a} * {32'b0, e1_b};
    wire        mul_an = e1_a[31];
    wire        mul_bn = e1_b[31];
    // signed product = unsigned product - 2^32*(a<0 ? b : 0) - 2^32*(b<0 ? a : 0)
    // so the correction only touches the HIGH word.
    wire [31:0] mul_hi_ss = mul_uu[63:32] - (mul_an ? e1_b : 32'b0) - (mul_bn ? e1_a : 32'b0);
    wire [31:0] mul_hi_su = mul_uu[63:32] - (mul_an ? e1_b : 32'b0);
""",
    """    // ---------------- RV32IM multiply (executed in M1, see the MEM stage) ----------------
    reg        mul_busy, mul_done;
    reg [63:0] mul_p;
    wire       em_mul_op = em_valid && (em_aluop >= ALU_MUL) && (em_aluop <= ALU_MULHU);
    wire       mul_stall = em_mul_op && !mul_done;
    // signed high half = unsigned high half - (a<0 ? b : 0) - (b<0 ? a : 0)
    wire [31:0] mul_sel = (em_aluop == ALU_MUL)    ? mul_p[31:0] :
                          (em_aluop == ALU_MULHU)  ? mul_p[63:32] :
                          (em_aluop == ALU_MULHSU) ? (mul_p[63:32] - (em_a[31] ? em_b : 32'b0)) :
                                                     (mul_p[63:32] - (em_a[31] ? em_b : 32'b0)
                                                                   - (em_b[31] ? em_a : 32'b0));
""", "m1 mul decls")

rep("    wire       div_stall   = em_div_op && !div_done;",
    "    wire       div_stall   = em_div_op && !div_done;\n    wire       mcyc_stall = div_stall || mul_stall;",
    "mcyc stall")
rep("(em_is_store && bus_busy) || div_stall;", "(em_is_store && bus_busy) || mcyc_stall;", "memstall mul")

# mul FSM + retire, placed right before the divider logic in the MEM stage
rep("""            // ---- RV32IM divider: 32 restoring steps ----
            if (div_busy) begin""",
    """            // ---- RV32IM multiply: 2 cycles (DSP cascade, then sign correction) ----
            if (em_mul_op && !mul_done) begin
                if (!mul_busy) begin
                    mul_p    <= {32'b0, em_a} * {32'b0, em_b};
                    mul_busy <= 1'b1;
                end else begin
                    mul_busy <= 1'b0;
                    mul_done <= 1'b1;
                end
            end else if (mul_done && !em_mul_op) begin
                mul_done <= 1'b0;
            end

            // ---- RV32IM divider: 32 restoring steps ----
            if (div_busy) begin""", "mul fsm")

# retire branch for mul in the MEM stage
rep("""            // ---- MEM stage ----
            if (em_div_op && div_done) begin""",
    """            // ---- MEM stage ----
            if (em_mul_op && mul_done) begin
                mw_valid  <= em_valid;
                mw_alu    <= mul_sel;
                mw_load   <= 32'b0;
                mw_pc4    <= em_pc4;
                mw_imm    <= em_imm;
                mw_rd     <= em_rd;
                mw_reg_we <= em_reg_we;
                mw_wb_src <= em_wb_src;
                em_valid  <= 1'b0;
                mul_done  <= 1'b0;
            end else if (em_mul_op) begin
                // waiting for the DSP cascade
            end else if (em_div_op && div_done) begin""", "mul retire")

# hazards: mul is long-latency too (range check on the aluop)
rep("""    wire e1_dv = e1_valid && e1_div;
    wire em_dv = em_valid && em_div;
    wire de_dv = de_valid && de_div;""",
    """    wire e1_dv = e1_valid && (e1_div || (e1_aluop >= ALU_MUL && e1_aluop <= ALU_MULHU));
    wire em_dv = em_valid && (em_div || (em_aluop >= ALU_MUL && em_aluop <= ALU_MULHU));
    wire de_dv = de_valid && (de_div || (de_aluop >= ALU_MUL && de_aluop <= ALU_MULHU));""",
    "mul hazards")

rep("            em_a<=0; em_b<=0; em_aluop<=0;",
    "            em_a<=0; em_b<=0; em_aluop<=0;\n            mul_busy<=0; mul_done<=0; mul_p<=0;",
    "mul reset")

open(dst, "w").write(s)
print("RV32IM ->", dst)
