p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

def rep(old, new, cnt=1):
    global s
    assert old in s, "NOT FOUND: " + old[:60]
    s = s.replace(old, new, cnt)

# 1) CSR declarations
rep("    // ---------------- fetch queue ----------------",
"""    // ---------------- CSR ----------------
    reg [31:0] csr_mstatus, csr_mie, csr_mtvec, csr_mscratch, csr_mepc, csr_mcause, csr_mtval;
    reg        trap_r, mret_r;
    reg [31:0] trap_target_r, mret_target_r;

    // ---------------- fetch queue ----------------""")

# 2) de fields
rep("    reg [31:0] de_pred_target;",
"""    reg [31:0] de_pred_target;
    reg        de_is_csr, de_is_ecall, de_is_ebreak, de_is_mret, de_illegal;
    reg [2:0]  de_csr_op;
    reg [11:0] de_csr_addr;
    reg [31:0] de_inst;""")

# 3) e1 fields
rep("    reg [31:0] e1_pred_target;",
"""    reg [31:0] e1_pred_target;
    reg        e1_is_csr, e1_is_ecall, e1_is_ebreak, e1_is_mret, e1_illegal;
    reg [2:0]  e1_csr_op;
    reg [11:0] e1_csr_addr;
    reg [31:0] e1_inst;""")

# 4) system decode + legal
rep("    wire [4:0] id_rd  = d_inst[11:7];",
"""    wire [4:0] id_rd  = d_inst[11:7];
    wire        id_is_system = (id_opcode == 7'b1110011);
    wire        id_is_csr    = id_is_system && (id_funct3 != 3'b000);
    wire [11:0] id_csr_addr  = d_inst[31:20];
    wire        id_is_ecall  = id_is_system && (id_funct3 == 3'b000) && (d_inst[31:20] == 12'h000);
    wire        id_is_ebreak = id_is_system && (id_funct3 == 3'b000) && (d_inst[31:20] == 12'h001);
    wire        id_is_mret   = id_is_system && (id_funct3 == 3'b000) && (d_inst[31:20] == 12'h302);
    wire id_legal =
        (id_opcode == 7'b0110111) || (id_opcode == 7'b0010111) ||
        (id_opcode == 7'b1101111) ||
        (id_opcode == 7'b1100111 && id_funct3 == 3'b000) ||
        (id_opcode == 7'b1100011 && id_funct3 != 3'b010 && id_funct3 != 3'b011) ||
        (id_opcode == 7'b0000011 && (id_funct3 == 3'b000 || id_funct3 == 3'b001 ||
                                     id_funct3 == 3'b010 || id_funct3 == 3'b100 || id_funct3 == 3'b101)) ||
        (id_opcode == 7'b0100011 && (id_funct3 == 3'b000 || id_funct3 == 3'b001 || id_funct3 == 3'b010)) ||
        (id_opcode == 7'b0010011 && ((id_funct3 != 3'b001 && id_funct3 != 3'b101) ||
                                     (id_funct7 == 7'b0000000) ||
                                     (id_funct7 == 7'b0100000 && id_funct3 == 3'b101))) ||
        (id_opcode == 7'b0110011 && ((id_funct7 == 7'b0000000) ||
                                     (id_funct7 == 7'b0100000 && (id_funct3 == 3'b000 || id_funct3 == 3'b101)))) ||
        (id_opcode == 7'b0001111) ||
        (id_opcode == 7'b1110011 && (id_is_csr || id_is_ecall || id_is_ebreak || id_is_mret));
    wire id_illegal = ~id_legal;""")

# 5) SYSTEM case in decode
rep("          7'b1100111: begin id_reg_we=1'b1; id_alu_src=1'b1; id_wb_src=WB_PC4; id_uses_rs1=1'b1; end",
"""          7'b1100111: begin id_reg_we=1'b1; id_alu_src=1'b1; id_wb_src=WB_PC4; id_uses_rs1=1'b1; end
          7'b1110011: begin if (id_funct3 != 3'b000) id_reg_we=1'b1; id_uses_rs1=1'b1; end""")

# 6) CSR/trap block before ex_wb_value
rep("    // 最终写回值（LUI 取立即数，jal/jalr 取 pc+4）",
"""    // ---------------- CSR / trap (EX2) ----------------
    reg [31:0] csr_rdata;
    always @* begin
        case (e1_csr_addr)
          12'h300: csr_rdata = csr_mstatus;
          12'h304: csr_rdata = csr_mie;
          12'h305: csr_rdata = csr_mtvec;
          12'h340: csr_rdata = csr_mscratch;
          12'h341: csr_rdata = csr_mepc;
          12'h342: csr_rdata = csr_mcause;
          12'h343: csr_rdata = csr_mtval;
          12'h344: csr_rdata = {24'b0, timer_irq, 7'b0};
          default: csr_rdata = 32'b0;
        endcase
    end
    wire [31:0] csr_src   = e1_csr_op[2] ? {27'b0, e1_rs1} : e1_a;
    wire [31:0] csr_wdata = (e1_csr_op == 3'b001) ? csr_src :
                            (e1_csr_op == 3'b010) ? (csr_rdata |  csr_src) :
                                                    (csr_rdata & ~csr_src);
    wire csr_wen = e1_valid && e1_is_csr &&
                   ((e1_csr_op == 3'b001) || (csr_src != 32'b0));
    wire exc_ecall      = e1_valid && e1_is_ecall;
    wire exc_ebreak     = e1_valid && e1_is_ebreak;
    wire exc_illegal    = e1_valid && e1_illegal;
    wire exc_misaligned = e1_valid && (e1_mem_ren || e1_mem_we) && !mem_stall &&
                          ((e1_funct3 == 3'b001 && ex_result[0]) ||
                           (e1_funct3 == 3'b010 && ex_result[1:0] != 2'b00));
    wire exc_any        = exc_ecall || exc_ebreak || exc_illegal || exc_misaligned;
    wire irq_taken      = e1_valid && timer_irq && csr_mstatus[3] && csr_mie[7];
    wire trap           = exc_any || irq_taken;
    wire [31:0] trap_cause = exc_illegal    ? 32'd2 :
                             exc_misaligned ? (e1_mem_we ? 32'd6 : 32'd4) :
                             exc_ebreak     ? 32'd3 :
                             exc_ecall      ? 32'd11 : 32'h8000_0007;
    wire [31:0] trap_tval  = exc_illegal    ? e1_inst :
                             exc_misaligned ? ex_result : 32'b0;
    wire [31:0] trap_vec_base = {csr_mtvec[31:2], 2'b00};
    wire [31:0] trap_vector   = (csr_mtvec[1:0] == 2'b01 && irq_taken && !exc_any)
                              ? (trap_vec_base + {26'b0, trap_cause[3:0], 2'b00})
                              : trap_vec_base;
    wire do_mret = e1_valid && e1_is_mret;

    // 最终写回值（LUI 取立即数，jal/jalr 取 pc+4）""")

# 7) wb value includes CSR
rep("""    wire [31:0] ex_wb_value = (e1_opcode==7'b0110111) ? e1_imm :
                             (ex_is_jal || ex_is_jalr) ? e1_pc4 : ex_result;""",
"""    wire [31:0] ex_wb_value = e1_is_csr ? csr_rdata :
                             (e1_opcode==7'b0110111) ? e1_imm :
                             (ex_is_jal || ex_is_jalr) ? e1_pc4 : ex_result;""")

# 8) trap/mret registration after redirect regs
rep("    assign branch_taken = redirect_r;",
"""    assign branch_taken = redirect_r;
    always @(posedge clk) begin
        trap_r <= (trap || irq_taken) && !trap_r;
        trap_target_r <= trap_vector;
        mret_r <= do_mret && !trap && !irq_taken && !mret_r;
        mret_target_r <= csr_mepc;
    end""")

# 9) flush_reg includes trap/mret
rep("    wire flush_reg = redirect_r;", "    wire flush_reg = redirect_r || trap_r || mret_r;")

# 10) pc priority
rep("            if (redirect_r) pc <= redirect_target_r;",
"""            if (trap_r) pc <= trap_target_r;
            else if (mret_r) pc <= mret_target_r;
            else if (redirect_r) pc <= redirect_target_r;""")

# 11) advance: trap/mret branch
rep("""            if (redirect_r) begin
                d_valid <= 1'b0;
                de_valid <= 1'b0;
                e1_valid <= 1'b0;
            end else if (1'b0) begin""",
"""            if (redirect_r) begin
                d_valid <= 1'b0;
                de_valid <= 1'b0;
                e1_valid <= 1'b0;
            end else if (trap || do_mret) begin
                e1_valid <= 1'b0;
                de_valid <= 1'b0;
            end else if (1'b0) begin""")

# 12) sequential CSR writes / trap / mret updates
rep("            if (mw_valid && mw_reg_we && (mw_rd!=0)) regs[mw_rd] <= wb_data;",
"""            if (mw_valid && mw_reg_we && (mw_rd!=0)) regs[mw_rd] <= wb_data;
            if (csr_wen) begin
                case (e1_csr_addr)
                  12'h300: csr_mstatus  <= csr_wdata;
                  12'h304: csr_mie      <= csr_wdata;
                  12'h305: csr_mtvec    <= csr_wdata;
                  12'h340: csr_mscratch <= csr_wdata;
                  12'h341: csr_mepc     <= csr_wdata;
                  12'h342: csr_mcause   <= csr_wdata;
                  12'h343: csr_mtval    <= csr_wdata;
                  default: ;
                endcase
            end
            if (trap) begin
                csr_mepc   <= e1_pc;
                csr_mcause <= trap_cause;
                csr_mtval  <= trap_tval;
                csr_mstatus[7] <= csr_mstatus[3];
                csr_mstatus[3] <= 1'b0;
            end
            if (do_mret) begin
                csr_mstatus[3] <= csr_mstatus[7];
                csr_mstatus[7] <= 1'b1;
            end""")

# 13) reset additions
rep("            redirect_r<=0; redirect_target_r<=0;",
"""            redirect_r<=0; redirect_target_r<=0;
            csr_mstatus<=0; csr_mie<=0; csr_mtvec<=0; csr_mscratch<=0;
            csr_mepc<=0; csr_mcause<=0; csr_mtval<=0;
            trap_r<=0; mret_r<=0; trap_target_r<=0; mret_target_r<=0;
            de_is_csr<=0; de_csr_op<=0; de_csr_addr<=0; de_is_ecall<=0; de_is_ebreak<=0; de_is_mret<=0; de_illegal<=0; de_inst<=0;
            e1_is_csr<=0; e1_csr_op<=0; e1_csr_addr<=0; e1_is_ecall<=0; e1_is_ebreak<=0; e1_is_mret<=0; e1_illegal<=0; e1_inst<=0;""")

# 14) normal advance: latch de/e1 system fields
rep("""                e1_alu_a_pc<= de_alu_a_pc;
                e1_wb_src<= de_wb_src;
                e1_pred_taken<= de_pred_taken;
                e1_pred_target<= de_pred_target;

                de_valid <= d_valid;""",
"""                e1_alu_a_pc<= de_alu_a_pc;
                e1_wb_src<= de_wb_src;
                e1_pred_taken<= de_pred_taken;
                e1_pred_target<= de_pred_target;
                e1_is_csr<= de_is_csr; e1_csr_op<= de_csr_op; e1_csr_addr<= de_csr_addr;
                e1_is_ecall<= de_is_ecall; e1_is_ebreak<= de_is_ebreak; e1_is_mret<= de_is_mret;
                e1_illegal<= de_illegal; e1_inst<= de_inst;

                de_valid <= d_valid;""")

rep("""                de_pred_taken<= d_pred_taken;
                de_pred_target<= d_pred_target;
            end""",
"""                de_pred_taken<= d_pred_taken;
                de_pred_target<= d_pred_target;
                de_is_csr<= id_is_csr; de_csr_op<= id_funct3; de_csr_addr<= id_csr_addr;
                de_is_ecall<= id_is_ecall; de_is_ebreak<= id_is_ebreak; de_is_mret<= id_is_mret;
                de_illegal<= id_illegal; de_inst<= d_inst;
            end""")

# 15) ld_stall de->E2 branch: e1 system fields
rep("""                    e1_alu_a_pc<= de_alu_a_pc;
                    e1_wb_src<= de_wb_src;
                    e1_pred_taken<= de_pred_taken;
                    e1_pred_target<= de_pred_target;
                    de_valid <= 1'b0;""",
"""                    e1_alu_a_pc<= de_alu_a_pc;
                    e1_wb_src<= de_wb_src;
                    e1_pred_taken<= de_pred_taken;
                    e1_pred_target<= de_pred_target;
                    e1_is_csr<= de_is_csr; e1_csr_op<= de_csr_op; e1_csr_addr<= de_csr_addr;
                    e1_is_ecall<= de_is_ecall; e1_is_ebreak<= de_is_ebreak; e1_is_mret<= de_is_mret;
                    e1_illegal<= de_illegal; e1_inst<= de_inst;
                    de_valid <= 1'b0;""")

open(p, "w").write(s)
print("CSR/trap patch applied")
