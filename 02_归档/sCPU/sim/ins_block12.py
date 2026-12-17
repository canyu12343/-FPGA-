import io
p = "/mnt/d/紫光同创/sCPU_200H_queue/双发射WIP/sim/patch_rv32im.py"
s = io.open(p, encoding="utf-8").read()

block = '''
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
    "    wire       div_stall   = em_div_op && !div_done;\\n    wire       mcyc_stall = div_stall || mul_stall;",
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
    "            em_a<=0; em_b<=0; em_aluop<=0;\\n            mul_busy<=0; mul_done<=0; mul_p<=0;",
    "mul reset")

'''

marker = 'open(dst, "w").write(s)'
assert s.count(marker) == 1
s = s.replace(marker, block + marker, 1)
io.open(p, "w", encoding="utf-8").write(s)
print("inserted block 12 (M1 multiply)")
