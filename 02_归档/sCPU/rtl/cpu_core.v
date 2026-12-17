// 8-stage RV32I core for 200MHz (single issue; CSR/trap to be added).
// F1 PC/BTB -> F2 IMEM -> F3 queue -> D decode/regread -> E1 forward
// -> E2 ALU/branch -> M1 data req -> M2 data rsp -> WB
module cpu_core (
    input wire clk,
    input wire rst,
    output reg         ibus_req_valid,
    input  wire        ibus_req_ready,
    output reg  [31:0] ibus_req_addr,
    input  wire        ibus_rsp_valid,
    output wire        ibus_rsp_ready,
    input  wire [31:0] ibus_rsp_rdata,
    input  wire        ibus_rsp_err,
    output reg         ibus1_req_valid,
    output reg  [31:0] ibus1_req_addr,
    input  wire        ibus1_req_ready,
    input  wire        ibus1_rsp_valid,
    output wire        ibus1_rsp_ready,
    input  wire [31:0] ibus1_rsp_rdata,
    input  wire        ibus1_rsp_err,
    output reg         dbus_req_valid,
    input  wire        dbus_req_ready,
    output reg  [31:0] dbus_req_addr,
    output reg         dbus_req_we,
    output reg  [31:0] dbus_req_wdata,
    output reg  [3:0]  dbus_req_wstrb,
    input  wire        dbus_rsp_valid,
    output wire        dbus_rsp_ready,
    input  wire [31:0] dbus_rsp_rdata,
    input  wire        dbus_rsp_err,
    input  wire        timer_irq,
    output wire        branch_taken
);
    localparam [4:0] ALU_ADD=5'd0, ALU_SUB=5'd1, ALU_AND=5'd2, ALU_OR=5'd3,
                     ALU_XOR=5'd4, ALU_SLL=5'd5, ALU_SRL=5'd6, ALU_SRA=5'd7,
                     ALU_SLT=5'd8, ALU_SLTU=5'd9,
                     ALU_MUL=5'd10, ALU_MULH=5'd11, ALU_MULHSU=5'd12, ALU_MULHU=5'd13,
                     ALU_DIV=5'd14, ALU_DIVU=5'd15, ALU_REM=5'd16, ALU_REMU=5'd17;
    localparam [1:0] WB_ALU=2'd0, WB_MEM=2'd1, WB_PC4=2'd2, WB_IMM=2'd3;

    reg [31:0] pc;
    reg [31:0] regs [0:31];
    integer i;

    // ---------------- BTB / RAS ----------------
    reg        btb_valid [0:127];
    reg [22:0] btb_tag   [0:127];
    reg [31:0] btb_target[0:127];
    reg [1:0]  btb_cnt   [0:127];
    reg        btb_ret   [0:127];
    reg [31:0] ras_mem [0:7];
    reg [3:0]  ras_sp;
    integer bi;
    wire [6:0]  btb_idx = pc[8:2];
    wire        btb_hit = btb_valid[btb_idx] && (btb_tag[btb_idx] == pc[31:9]);
    wire        btb_ret_hit = btb_hit && btb_ret[btb_idx] && (ras_sp != 4'd0);
    wire [31:0] btb_pred_target = btb_ret_hit ? ras_mem[ras_sp - 4'd1] : btb_target[btb_idx];
    wire        btb_pred_taken  = btb_hit && (btb_ret_hit ? 1'b1 : btb_cnt[btb_idx][1]);

    // ---------------- CSR ----------------
    reg [31:0] csr_mstatus, csr_mie, csr_mtvec, csr_mscratch, csr_mepc, csr_mcause, csr_mtval;
    reg        trap_r, mret_r;
    reg [31:0] trap_target_r, mret_target_r;

    // ---------------- fetch queue ----------------
    reg [31:0] q_inst [0:7];
    reg [31:0] q_pc   [0:7];
    reg [31:0] q_ptgt [0:7];
    reg        q_ptk  [0:7];
    reg [2:0]  q_head, q_tail;
    reg [3:0]  q_cnt;
    reg        rsp_expect;
    reg        req_ptk_r;
    reg [31:0] req_pc_r, req_ptgt_r;

    // ---------------- IF/ID (D input) ----------------
    reg        d_valid;
    reg [31:0] d_inst, d_pc;
    reg        d_pred_taken;
    reg [31:0] d_pred_target;

    // ---------------- ID/EX (E1 input) ----------------
    reg        de_valid;
    reg [31:0] de_pc, de_pc4, de_rs1_val, de_rs2_val, de_imm;
    reg [4:0]  de_rs1, de_rs2, de_rd;
    reg [2:0]  de_funct3;
    reg [6:0]  de_opcode;
    reg [4:0]  de_aluop;
    reg        de_div;
    reg        de_reg_we, de_mem_we, de_mem_ren, de_alu_src, de_alu_a_pc;
    reg        de_uses_rs1, de_uses_rs2;
    reg [1:0]  de_wb_src;
    reg        de_pred_taken;
    reg [31:0] de_pred_target;
    reg        de_is_csr, de_is_ecall, de_is_ebreak, de_is_mret, de_illegal;
    reg [2:0]  de_csr_op;
    reg [11:0] de_csr_addr;
    reg [31:0] de_inst;

    // ---------------- E1/E2 ----------------
    reg        e1_valid;
    reg [31:0] e1_a, e1_b, e1_imm, e1_pc, e1_pc4, e1_rs2;
    reg [4:0]  e1_rd, e1_rs1;
    reg [2:0]  e1_funct3;
    reg [6:0]  e1_opcode;
    reg [4:0]  e1_aluop;
    reg        e1_div;
    reg        e1_reg_we, e1_mem_we, e1_mem_ren, e1_alu_a_pc;
    reg [1:0]  e1_wb_src;
    reg        e1_pred_taken;
    reg [31:0] e1_pred_target;
    reg        e1_is_csr, e1_is_ecall, e1_is_ebreak, e1_is_mret, e1_illegal;
    reg [2:0]  e1_csr_op;
    reg [11:0] e1_csr_addr;
    reg [31:0] e1_inst;

    // ---------------- EX/MEM ----------------
    reg        em_valid;
    reg [31:0] em_alu, em_store_data, em_pc4, em_imm;
    reg [4:0]  em_rd;
    reg [2:0]  em_funct3;
    reg        em_reg_we, em_mem_we, em_mem_ren;
    reg        em_div;
    reg [31:0] em_a, em_b;          // divider operands carried into M1
    reg [4:0]  em_aluop;
    reg [1:0]  em_wb_src;

    // ---------------- MEM/WB ----------------
    reg        mw_valid;
    reg [31:0] mw_alu, mw_load, mw_pc4, mw_imm;
    reg [4:0]  mw_rd;
    reg        mw_reg_we;
    reg [1:0]  mw_wb_src;

    // ---------------- RV32IM divide (32-cycle restoring, occupies M1) ----------------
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
    reg        load_wait;
    wire       em_is_load  = em_valid && em_mem_ren;
    wire       em_is_store = em_valid && em_mem_we;
    wire       em_mem      = em_is_load || em_is_store;
    wire       ld_rsp      = load_wait && dbus_rsp_valid;
    wire       div_stall   = em_div_op && !div_done;
    wire       mcyc_stall = div_stall || mul_stall;
    wire       mem_stall   = (em_is_load && !ld_rsp) || (em_is_store && bus_busy) || mcyc_stall;

    // ---------------- EX2 branch ----------------
    wire ex_is_branch = (e1_opcode == 7'b1100011);
    wire ex_is_jal    = (e1_opcode == 7'b1101111);
    wire ex_is_jalr   = (e1_opcode == 7'b1100111);
    wire ex_control   = ex_is_branch || ex_is_jal || ex_is_jalr;
    reg  branch_cond;
    always @* begin
        case (e1_funct3)
          3'b000: branch_cond = (e1_a == e1_b);
          3'b001: branch_cond = (e1_a != e1_b);
          3'b100: branch_cond = ($signed(e1_a) <  $signed(e1_b));
          3'b101: branch_cond = ($signed(e1_a) >= $signed(e1_b));
          3'b110: branch_cond = (e1_a <  e1_b);
          3'b111: branch_cond = (e1_a >= e1_b);
          default: branch_cond = 1'b0;
        endcase
    end
    wire        ex_actual_taken  = ex_is_branch ? branch_cond : (ex_is_jal || ex_is_jalr);
    wire [31:0] ex_actual_target = ex_is_jalr ? ((e1_a + e1_imm) & 32'hffff_fffe)
                                              : (e1_pc + e1_imm);
    wire        ex_pred_ok = ex_control
                    ? ((e1_pred_taken == ex_actual_taken) &&
                       (!ex_actual_taken || (e1_pred_target == ex_actual_target)))
                    : !e1_pred_taken;
    wire        redirect = e1_valid && !ex_pred_ok && !mem_stall;
    wire [31:0] redirect_target = ex_actual_taken ? ex_actual_target : (e1_pc + 32'd4);
    reg         redirect_r;
    reg  [31:0] redirect_target_r;
    assign branch_taken = redirect_r;
    always @(posedge clk) begin
        if (rst) begin
            trap_r <= 1'b0;
            mret_r <= 1'b0;
            trap_target_r <= 32'b0;
            trap_epc_r <= 32'b0;
            trap_cause_r <= 32'b0;
            trap_tval_r <= 32'b0;
            trap_irq_r <= 1'b0;
        end else begin
            trap_r <= trap && !trap_r;
            trap_target_r <= trap_vector;
            trap_epc_r   <= e1_pc;
            trap_cause_r <= trap_cause;
            trap_tval_r  <= trap_tval;
            trap_irq_r   <= irq_taken;
            mret_r <= do_mret && !trap && !mret_r;
        end
    end

    // ---------------- RV32IM multiply (executed in M1, see the MEM stage) ----------------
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

    // ---------------- ALU result (EX2, combinational) ----------------
    reg [31:0] ex_result;
    always @* begin
        case (e1_aluop)
          ALU_ADD: ex_result = e1_alu_a_pc ? (e1_pc + e1_b) : (e1_a + e1_b);
          ALU_SUB: ex_result = e1_a - e1_b;
          ALU_AND: ex_result = e1_a & e1_b;
          ALU_OR:  ex_result = e1_a | e1_b;
          ALU_XOR: ex_result = e1_a ^ e1_b;
          ALU_SLL: ex_result = e1_a << e1_b[4:0];
          ALU_SRL: ex_result = e1_a >> e1_b[4:0];
          ALU_SRA: ex_result = $signed(e1_a) >>> e1_b[4:0];
          ALU_SLT: ex_result = ($signed(e1_a) < $signed(e1_b)) ? 32'd1 : 32'd0;
          ALU_SLTU:ex_result = (e1_a < e1_b) ? 32'd1 : 32'd0;
          ALU_MUL, ALU_MULH, ALU_MULHSU, ALU_MULHU: ex_result = 32'b0; // done in M1
          ALU_DIV, ALU_DIVU, ALU_REM, ALU_REMU: ex_result = 32'b0; // filled in by the divider
          default: ex_result = 32'b0;
        endcase
    end

    // ---------------- CSR / trap (EX2) ----------------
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
    wire csr_wen = e1_valid && e1_is_csr && !redirect_r && !e1_illegal &&
                   ((e1_csr_op == 3'b001) || (csr_src != 32'b0));
    wire exc_ecall      = e1_valid && e1_is_ecall;
    wire exc_ebreak     = e1_valid && e1_is_ebreak;
    wire exc_illegal    = e1_valid && e1_illegal;
    wire exc_misaligned = e1_valid && (e1_mem_ren || e1_mem_we) && !mem_stall &&
                          ((e1_funct3 == 3'b001 && ex_result[0]) ||
                           (e1_funct3 == 3'b010 && ex_result[1:0] != 2'b00));
    wire exc_any        = exc_ecall || exc_ebreak || exc_illegal || exc_misaligned;
    wire irq_taken      = e1_valid && timer_irq && csr_mstatus[3] && csr_mie[7];
    wire trap           = (exc_any || irq_taken) && !redirect_r;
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
    wire do_mret = e1_valid && e1_is_mret && !redirect_r;

    // 最终写回值（LUI 取立即数，jal/jalr 取 pc+4）
    wire [31:0] ex_wb_value = e1_is_csr ? csr_rdata :
                             (e1_opcode==7'b0110111) ? e1_imm :
                             (ex_is_jal || ex_is_jalr) ? e1_pc4 : ex_result;

    // ---------------- WB ----------------
    wire [31:0] wb_data = (mw_wb_src==WB_MEM) ? mw_load :
                          (mw_wb_src==WB_PC4) ? mw_pc4 :
                          (mw_wb_src==WB_IMM) ? mw_imm : mw_alu;
    wire mw_can_fwd = mw_valid && mw_reg_we && (mw_rd != 0);
    wire em_can_fwd = em_valid && em_reg_we && (em_rd != 0) && !em_mem_ren;
    wire e1_can_fwd = e1_valid && e1_reg_we && (e1_rd != 0) && !e1_mem_ren && !e1_mem_we;

    reg [7:0]  ld_byte;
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

    // ---------------- E1 forwarding ----------------
    wire ld_fwd = ld_rsp && em_mem_ren && (em_rd != 0);
    wire [31:0] de_rs1_fwd = (de_rs1==0) ? 32'b0 :
        (ld_fwd && (em_rd==de_rs1)) ? ld_ext :
        (e1_can_fwd && (e1_rd==de_rs1)) ? ex_wb_value :
        (em_can_fwd && (em_rd==de_rs1)) ? em_alu :
        (mw_can_fwd && (mw_rd==de_rs1)) ? wb_data : de_rs1_val;
    wire [31:0] de_rs2_fwd = (de_rs2==0) ? 32'b0 :
        (ld_fwd && (em_rd==de_rs2)) ? ld_ext :
        (e1_can_fwd && (e1_rd==de_rs2)) ? ex_wb_value :
        (em_can_fwd && (em_rd==de_rs2)) ? em_alu :
        (mw_can_fwd && (mw_rd==de_rs2)) ? wb_data : de_rs2_val;
    wire [31:0] de_alu_b = de_alu_src ? de_imm : de_rs2_fwd;

    // ---------------- decode (D stage) ----------------
    wire [6:0] id_opcode = d_inst[6:0];
    wire [2:0] id_funct3 = d_inst[14:12];
    wire [6:0] id_funct7 = d_inst[31:25];
    wire [4:0] id_rs1 = d_inst[19:15];
    wire [4:0] id_rs2 = d_inst[24:20];
    wire [4:0] id_rd  = d_inst[11:7];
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
                                     (id_funct7 == 7'b0000001) ||
                                     (id_funct7 == 7'b0100000 && (id_funct3 == 3'b000 || id_funct3 == 3'b101)))) ||
        (id_opcode == 7'b0001111) ||
        (id_opcode == 7'b1110011 && (id_is_csr || id_is_ecall || id_is_ebreak || id_is_mret));
    wire id_illegal = ~id_legal;
    reg [31:0] id_imm;
    always @* begin
        case (id_opcode)
          7'b0010011, 7'b0000011, 7'b1100111: id_imm = {{20{d_inst[31]}}, d_inst[31:20]};
          7'b0100011: id_imm = {{20{d_inst[31]}}, d_inst[31:25], d_inst[11:7]};
          7'b1100011: id_imm = {{19{d_inst[31]}}, d_inst[31], d_inst[7], d_inst[30:25], d_inst[11:8], 1'b0};
          7'b0110111, 7'b0010111: id_imm = {d_inst[31:12], 12'b0};
          7'b1101111: id_imm = {{11{d_inst[31]}}, d_inst[31], d_inst[19:12], d_inst[20], d_inst[30:21], 1'b0};
          default: id_imm = 32'b0;
        endcase
    end
    reg id_reg_we, id_mem_we, id_mem_ren, id_alu_src, id_alu_a_pc;
    reg id_uses_rs1, id_uses_rs2;
    reg [1:0] id_wb_src;
    reg [4:0] id_aluop;
    reg       id_div;
    always @* begin
        id_reg_we=1'b0; id_mem_we=1'b0; id_mem_ren=1'b0; id_alu_src=1'b0; id_alu_a_pc=1'b0;
        id_uses_rs1=1'b0; id_uses_rs2=1'b0; id_div=1'b0;
        id_wb_src=WB_ALU; id_aluop=ALU_ADD;
        case (id_opcode)
          7'b0110011: begin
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
          end
          7'b0010011: begin
            id_reg_we=1'b1; id_alu_src=1'b1; id_uses_rs1=1'b1;
            case (id_funct3)
              3'b000: id_aluop=ALU_ADD;
              3'b001: id_aluop=ALU_SLL;
              3'b010: id_aluop=ALU_SLT;
              3'b011: id_aluop=ALU_SLTU;
              3'b100: id_aluop=ALU_XOR;
              3'b101: id_aluop=(id_funct7==7'b0100000)?ALU_SRA:ALU_SRL;
              3'b110: id_aluop=ALU_OR;
              3'b111: id_aluop=ALU_AND;
            endcase
          end
          7'b0000011: begin id_reg_we=1'b1; id_mem_ren=1'b1; id_alu_src=1'b1; id_wb_src=WB_MEM; id_uses_rs1=1'b1; end
          7'b0100011: begin id_mem_we=1'b1; id_alu_src=1'b1; id_uses_rs1=1'b1; id_uses_rs2=1'b1; end
          7'b0110111: begin id_reg_we=1'b1; id_wb_src=WB_IMM; end
          7'b0010111: begin id_reg_we=1'b1; id_alu_src=1'b1; id_alu_a_pc=1'b1; end
          7'b1100011: begin id_uses_rs1=1'b1; id_uses_rs2=1'b1; end
          7'b1101111: begin id_reg_we=1'b1; id_wb_src=WB_PC4; end
          7'b1100111: begin id_reg_we=1'b1; id_alu_src=1'b1; id_wb_src=WB_PC4; id_uses_rs1=1'b1; end
          7'b1110011: begin if (id_funct3 != 3'b000) id_reg_we=1'b1; id_uses_rs1=1'b1; end
          default: begin end
        endcase
    end
    wire [31:0] id_rs1_val = (id_rs1==0) ? 32'b0 :
                            (mw_can_fwd && (mw_rd==id_rs1)) ? wb_data : regs[id_rs1];
    wire [31:0] id_rs2_val = (id_rs2==0) ? 32'b0 :
                            (mw_can_fwd && (mw_rd==id_rs2)) ? wb_data : regs[id_rs2];

    // ---------------- load-use hazard ----------------
    wire de_ld = de_valid && de_mem_ren && (de_rd != 0);
    wire e1_ld = e1_valid && e1_mem_ren && (e1_rd != 0);
    wire em_ld = em_valid && em_mem_ren && (em_rd != 0);
    // a divide keeps its destination busy while it runs, exactly like a load
    wire e1_dv = e1_valid && (e1_div || (e1_aluop >= ALU_MUL && e1_aluop <= ALU_MULHU));
    wire em_dv = em_valid && (em_div || (em_aluop >= ALU_MUL && em_aluop <= ALU_MULHU));
    wire de_dv = de_valid && (de_div || (de_aluop >= ALU_MUL && de_aluop <= ALU_MULHU));
    wire de_haz = (e1_ld && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_ld && !ld_rsp && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd))) ||
                  (e1_dv && ((de_uses_rs1 && de_rs1==e1_rd) || (de_uses_rs2 && de_rs2==e1_rd))) ||
                  (em_dv && ((de_uses_rs1 && de_rs1==em_rd) || (de_uses_rs2 && de_rs2==em_rd)));
    wire d_haz  = (de_ld && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_ld && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd))) ||
                  (de_dv && ((id_uses_rs1 && id_rs1==de_rd) || (id_uses_rs2 && id_rs2==de_rd))) ||
                  (e1_dv && ((id_uses_rs1 && id_rs1==e1_rd) || (id_uses_rs2 && id_rs2==e1_rd)));
    wire de_stall = de_valid && de_haz;
    wire d_stall  = d_valid && d_haz;
    wire ld_stall = de_stall || d_stall;
    wire front_hold = mem_stall || ld_stall;

    // ---------------- fetch ----------------
    wire flush_reg = redirect_r || trap_r || mret_r;
    wire do_pop = (q_cnt != 4'd0) && !front_hold && !flush_reg;
    wire [3:0] q_next = {1'b0, q_cnt} + (rsp_expect ? 4'd1 : 4'd0) - (do_pop ? 4'd1 : 4'd0);
    wire q_space = q_next <= 4'd6;
    assign ibus_rsp_ready = !flush_reg;
    always @* begin
        ibus_req_valid  = !rst && !flush_reg && !mem_stall && !ld_stall && q_space;
        ibus_req_addr   = pc;
        ibus1_req_valid = 1'b0;
        ibus1_req_addr  = 32'b0;
    end
    assign ibus1_rsp_ready = 1'b0;

    // ---------------- data bus ----------------
    always @* begin
        dbus_req_addr  = {em_alu[31:2], 2'b00};
        dbus_req_we    = em_mem_we;
        dbus_req_wdata = em_store_data << (8*em_alu[1:0]);
        case (em_funct3)
          3'b000: dbus_req_wstrb = 4'b0001 << em_alu[1:0];
          3'b001: dbus_req_wstrb = em_alu[1] ? 4'b1100 : 4'b0011;
          3'b010: dbus_req_wstrb = 4'b1111;
          default: dbus_req_wstrb = 4'b0000;
        endcase
        dbus_req_valid = em_mem && !bus_busy && !load_wait;
    end
    assign dbus_rsp_ready = bus_busy;

    reg [31:0] trap_epc_r, trap_cause_r, trap_tval_r;
    reg        trap_irq_r;
    reg        bt_upd_en, bt_upd_tk, bt_upd_ret, bt_upd_push, bt_upd_pop;
    reg [6:0]  bt_upd_idx;
    reg [22:0] bt_upd_tag;
    reg [31:0] bt_upd_tgt, bt_upd_link;

    // ---------------- sequential ----------------
    always @(posedge clk) begin
        if (rst) begin
            pc <= 32'b0;
            d_valid<=0; d_inst<=0; d_pc<=0; d_pred_taken<=0; d_pred_target<=0;
            de_valid<=0; de_pc<=0; de_pc4<=0; de_rs1_val<=0; de_rs2_val<=0; de_imm<=0;
            de_rs1<=0; de_rs2<=0; de_rd<=0; de_funct3<=0; de_opcode<=0; de_aluop<=0;
            de_reg_we<=0; de_mem_we<=0; de_mem_ren<=0; de_alu_src<=0; de_alu_a_pc<=0;
            de_wb_src<=0; de_pred_taken<=0; de_pred_target<=0;
            de_uses_rs1<=0; de_uses_rs2<=0;
            e1_valid<=0; e1_a<=0; e1_b<=0; e1_imm<=0; e1_pc<=0; e1_pc4<=0; e1_rs2<=0;
            e1_rd<=0; e1_rs1<=0; e1_funct3<=0; e1_opcode<=0; e1_aluop<=0;
            e1_reg_we<=0; e1_mem_we<=0; e1_mem_ren<=0; e1_alu_a_pc<=0; e1_wb_src<=0;
            e1_pred_taken<=0; e1_pred_target<=0;
            em_valid<=0; em_alu<=0; em_store_data<=0; em_pc4<=0; em_imm<=0; em_rd<=0;
            de_div<=0; e1_div<=0; em_div<=0;
            div_busy<=0; div_done<=0; div_cnt<=0; div_q<=0; div_r<=0; div_d<=0; div_res<=0;
            div_is_rem<=0; div_uns<=0; div_sqn<=0; div_sqr<=0; div_zero<=0; div_ovf<=0; div_a0<=0;
            em_a<=0; em_b<=0; em_aluop<=0;
            mul_busy<=0; mul_done<=0; mul_p<=0;
            em_funct3<=0; em_reg_we<=0; em_mem_we<=0; em_mem_ren<=0; em_wb_src<=0;
            mw_valid<=0; mw_alu<=0; mw_load<=0; mw_pc4<=0; mw_imm<=0; mw_rd<=0;
            mw_reg_we<=0; mw_wb_src<=0;
            bus_busy<=0; load_wait<=0;
            q_cnt<=0; q_head<=0; q_tail<=0; rsp_expect<=0;
            req_pc_r<=0; req_ptgt_r<=0; req_ptk_r<=0;
            redirect_r<=0; redirect_target_r<=0;
            bt_upd_en<=0; bt_upd_tk<=0; bt_upd_ret<=0; bt_upd_push<=0; bt_upd_pop<=0; bt_upd_idx<=0; bt_upd_tag<=0; bt_upd_tgt<=0; bt_upd_link<=0;
            csr_mstatus<=0; csr_mie<=0; csr_mtvec<=0; csr_mscratch<=0;
            csr_mepc<=0; csr_mcause<=0; csr_mtval<=0;
            // trap_r/mret_r are reset in their own block
            de_is_csr<=0; de_csr_op<=0; de_csr_addr<=0; de_is_ecall<=0; de_is_ebreak<=0; de_is_mret<=0; de_illegal<=0; de_inst<=0;
            e1_is_csr<=0; e1_csr_op<=0; e1_csr_addr<=0; e1_is_ecall<=0; e1_is_ebreak<=0; e1_is_mret<=0; e1_illegal<=0; e1_inst<=0;
            ras_sp<=0;
            for (bi=0;bi<8;bi=bi+1) ras_mem[bi]<=0;
            for (i=0;i<32;i=i+1) regs[i]<=0;
        end else begin
            regs[0] <= 32'b0;
            if (mw_valid && mw_reg_we && (mw_rd!=0)) regs[mw_rd] <= wb_data;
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
            if (trap_r) begin
                csr_mepc   <= trap_epc_r;
                csr_mcause <= trap_cause_r;
                csr_mtval  <= trap_tval_r;
                csr_mstatus[7] <= csr_mstatus[3];
                csr_mstatus[3] <= 1'b0;
            end
            if (do_mret) begin
                csr_mstatus[3] <= csr_mstatus[7];
                csr_mstatus[7] <= 1'b1;
            end

            redirect_r <= redirect && !redirect_r;
            redirect_target_r <= redirect_target;

            // BTB / RAS: capture the update at EX2, write the arrays one cycle later
            bt_upd_en   <= e1_valid && ex_control && !redirect_r;
            bt_upd_idx  <= e1_pc[8:2];
            bt_upd_tag  <= e1_pc[31:9];
            bt_upd_tgt  <= ex_actual_target;
            bt_upd_tk   <= ex_actual_taken;
            bt_upd_ret  <= (ex_is_jalr && (e1_rd==0) && (e1_rs1==1) && (e1_imm==0));
            bt_upd_push <= (ex_is_jal && e1_reg_we && (e1_rd==1));
            bt_upd_pop  <= (ex_is_jalr && (e1_rd==0) && (e1_rs1==1) && (e1_imm==0));
            bt_upd_link <= e1_pc + 32'd4;
            if (bt_upd_en) begin
                btb_ret[bt_upd_idx] <= bt_upd_ret;
                if (bt_upd_push) begin
                    ras_mem[ras_sp[2:0]] <= bt_upd_link;
                    if (ras_sp != 4'd8) ras_sp <= ras_sp + 4'd1;
                end else if (bt_upd_pop) begin
                    if (ras_sp != 4'd0) ras_sp <= ras_sp - 4'd1;
                end
                if (bt_upd_tk) begin
                    btb_valid[bt_upd_idx]  <= 1'b1;
                    btb_tag[bt_upd_idx]    <= bt_upd_tag;
                    btb_target[bt_upd_idx] <= bt_upd_tgt;
                    if (btb_cnt[bt_upd_idx] != 2'b11)
                        btb_cnt[bt_upd_idx] <= btb_cnt[bt_upd_idx] + 2'b01;
                end else if (btb_cnt[bt_upd_idx] != 2'b00) begin
                    btb_cnt[bt_upd_idx] <= btb_cnt[bt_upd_idx] - 2'b01;
                end
            end

            // pc on registered redirect
            if (trap_r) pc <= trap_target_r;
            else if (mret_r) pc <= csr_mepc;
            else if (redirect_r) pc <= redirect_target_r;

            // ---- RV32IM multiply: 2 cycles (DSP cascade, then sign correction) ----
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
            end else if (em_div_op && div_done) begin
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
                    div_q    <= st_a;
                    div_r    <= 33'b0;
                    div_d    <= st_b;
                    div_is_rem <= st_rem;
                    div_uns    <= st_uns;
                    div_sqn    <= em_a[31] ^ em_b[31];
                    div_sqr    <= em_a[31];
                    div_zero   <= (em_b == 32'b0);
                    div_ovf    <= (em_a == 32'h80000000) && (em_b == 32'hFFFFFFFF);
                    div_a0     <= em_a;
                end
            end else if (load_wait) begin
                if (dbus_rsp_valid) begin
                    load_wait <= 1'b0;
                    bus_busy  <= 1'b0;
                    mw_valid  <= em_valid && !dbus_rsp_err;
                    mw_alu    <= em_alu;
                    mw_load   <= ld_ext;
                    mw_pc4    <= em_pc4;
                    mw_imm    <= em_imm;
                    mw_rd     <= em_rd;
                    mw_reg_we <= em_reg_we;
                    mw_wb_src <= em_wb_src;
                    em_valid  <= 1'b0;
                end
            end else if (em_is_load) begin
                if (!bus_busy) begin
                    bus_busy  <= 1'b1;
                    load_wait <= 1'b1;
                end
            end else begin
                if (em_is_store && bus_busy) begin
                    // blocked by an outstanding store: hold EX/MEM, do not drop it
                end else begin
                    mw_valid  <= em_valid && !em_mem_we;
                    mw_alu    <= em_alu;
                    mw_load   <= 32'b0;
                    mw_pc4    <= em_pc4;
                    mw_imm    <= em_imm;
                    mw_rd     <= em_rd;
                    mw_reg_we <= em_reg_we;
                    mw_wb_src <= em_wb_src;
                    em_valid  <= 1'b0;
                    if (em_is_store && !bus_busy) bus_busy <= 1'b1;
                end
            end
            if (bus_busy && !load_wait && dbus_rsp_valid) bus_busy <= 1'b0;

            // ---- pipeline advance ----
            if (flush_reg) begin
                d_valid <= 1'b0;
                de_valid <= 1'b0;
                e1_valid <= 1'b0;
            end else if (1'b0) begin
                // branch resolves in EX2: it still goes to EM; kill E1/D
                de_valid <= 1'b0;
                e1_valid <= 1'b0;
                em_valid <= e1_valid;
                em_alu   <= ex_wb_value;
                em_a     <= e1_a;
                em_b     <= e1_b;
                em_aluop <= e1_aluop;
                em_store_data <= e1_rs2;
                em_pc4   <= e1_pc4;
                em_imm   <= e1_imm;
                em_rd    <= e1_rd;
                em_funct3<= e1_funct3;
                em_reg_we<= e1_reg_we;
                em_mem_we<= e1_mem_we;
                em_mem_ren<= e1_mem_ren;
                em_wb_src<= e1_wb_src;
                em_div   <= e1_div;
            end else if (mem_stall) begin
                // full freeze: hold all
            end else if (ld_stall) begin
                // E2 always advances into EM
                em_valid <= e1_valid;
                em_alu   <= ex_wb_value;
                em_a     <= e1_a;
                em_b     <= e1_b;
                em_aluop <= e1_aluop;
                em_store_data <= e1_rs2;
                em_pc4   <= e1_pc4;
                em_imm   <= e1_imm;
                em_rd    <= e1_rd;
                em_funct3<= e1_funct3;
                em_reg_we<= e1_reg_we;
                em_mem_we<= e1_mem_we;
                em_mem_ren<= e1_mem_ren;
                em_wb_src<= e1_wb_src;
                em_div   <= e1_div;
                if (de_stall) begin
                    // consumer in E1: hold de, bubble into E2
                    e1_valid <= 1'b0;
                end else begin
                    // consumer in D: advance de -> E2, de becomes bubble; D holds
                    e1_valid <= de_valid;
                    e1_a     <= de_rs1_fwd;
                    e1_b     <= de_alu_b;
                    e1_imm   <= de_imm;
                    e1_pc    <= de_pc;
                    e1_pc4   <= de_pc4;
                    e1_rs2   <= de_rs2_fwd;
                    e1_rd    <= de_rd;
                    e1_rs1   <= de_rs1;
                    e1_funct3<= de_funct3;
                    e1_opcode<= de_opcode;
                    e1_aluop <= de_aluop;
                e1_div   <= de_div;
                    e1_reg_we<= de_reg_we;
                    e1_mem_we<= de_mem_we;
                    e1_mem_ren<= de_mem_ren;
                    e1_alu_a_pc<= de_alu_a_pc;
                    e1_wb_src<= de_wb_src;
                    e1_pred_taken<= de_pred_taken;
                    e1_pred_target<= de_pred_target;
                    e1_is_csr<= de_is_csr; e1_csr_op<= de_csr_op; e1_csr_addr<= de_csr_addr;
                    e1_is_ecall<= de_is_ecall; e1_is_ebreak<= de_is_ebreak; e1_is_mret<= de_is_mret;
                    e1_illegal<= de_illegal; e1_inst<= de_inst;
                    de_valid <= 1'b0;
                end
            end else begin
                // normal advance
                em_valid <= e1_valid && !trap && !do_mret;
                em_alu   <= ex_wb_value;
                em_a     <= e1_a;
                em_b     <= e1_b;
                em_aluop <= e1_aluop;
                em_store_data <= e1_rs2;
                em_pc4   <= e1_pc4;
                em_imm   <= e1_imm;
                em_rd    <= e1_rd;
                em_funct3<= e1_funct3;
                em_reg_we<= e1_reg_we;
                em_mem_we<= e1_mem_we;
                em_mem_ren<= e1_mem_ren;
                em_wb_src<= e1_wb_src;
                em_div   <= e1_div;

                e1_valid <= de_valid && !trap && !do_mret;
                e1_a     <= de_rs1_fwd;
                e1_b     <= de_alu_b;
                e1_imm   <= de_imm;
                e1_pc    <= de_pc;
                e1_pc4   <= de_pc4;
                e1_rs2   <= de_rs2_fwd;
                e1_rd    <= de_rd;
                e1_rs1   <= de_rs1;
                e1_funct3<= de_funct3;
                e1_opcode<= de_opcode;
                e1_aluop <= de_aluop;
                e1_div   <= de_div;
                e1_reg_we<= de_reg_we;
                e1_mem_we<= de_mem_we;
                e1_mem_ren<= de_mem_ren;
                e1_alu_a_pc<= de_alu_a_pc;
                e1_wb_src<= de_wb_src;
                e1_pred_taken<= de_pred_taken;
                e1_pred_target<= de_pred_target;
                e1_is_csr<= de_is_csr; e1_csr_op<= de_csr_op; e1_csr_addr<= de_csr_addr;
                e1_is_ecall<= de_is_ecall; e1_is_ebreak<= de_is_ebreak; e1_is_mret<= de_is_mret;
                e1_illegal<= de_illegal; e1_inst<= de_inst;

                de_valid <= d_valid && !trap && !do_mret;
                de_pc    <= d_pc;
                de_pc4   <= d_pc + 32'd4;
                de_rs1_val <= id_rs1_val;
                de_rs2_val <= id_rs2_val;
                de_imm   <= id_imm;
                de_rs1   <= id_rs1;
                de_rs2   <= id_rs2;
                de_rd    <= id_rd;
                de_funct3<= id_funct3;
                de_opcode<= id_opcode;
                de_aluop <= id_aluop;
                de_div   <= id_div;
                de_reg_we<= id_reg_we;
                de_mem_we<= id_mem_we;
                de_mem_ren<= id_mem_ren;
                de_alu_src<= id_alu_src;
                de_alu_a_pc<= id_alu_a_pc;
                de_wb_src<= id_wb_src;
                de_uses_rs1<= id_uses_rs1; de_uses_rs2<= id_uses_rs2;
                de_pred_taken<= d_pred_taken;
                de_pred_target<= d_pred_target;
                de_is_csr<= id_is_csr; de_csr_op<= id_funct3; de_csr_addr<= id_csr_addr;
                de_is_ecall<= id_is_ecall; de_is_ebreak<= id_is_ebreak; de_is_mret<= id_is_mret;
                de_illegal<= id_illegal; de_inst<= d_inst;
            end

            // ---- fetch queue ----
            if (flush_reg) begin
                q_cnt <= 4'd0; q_head <= 3'd0; q_tail <= 3'd0; rsp_expect <= 1'b0;
                d_valid <= 1'b0;
            end else begin
                // pending fetch response must be enqueued even in a freeze cycle
                if (rsp_expect) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;
                    q_ptk[q_tail]  <= req_ptk_r;
                    q_ptgt[q_tail] <= req_ptgt_r;
                    q_tail <= q_tail + 2'd1;
                end
                rsp_expect <= ibus_req_valid && ibus_req_ready;
                if (!mem_stall) begin
                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);
                end
                if (do_pop) begin
                    d_inst <= q_inst[q_head];
                    d_pc   <= q_pc[q_head];
                    d_pred_taken  <= q_ptk[q_head];
                    d_pred_target <= q_ptgt[q_head];
                    d_valid <= 1'b1;
                    q_head <= q_head + 2'd1;
                end else if (!d_valid || ld_stall) begin
                    d_valid <= d_valid && ld_stall; // hold D on ld_stall
                end else begin
                    d_valid <= 1'b0;
                end
                q_cnt <= q_next;
                end else begin
                    q_cnt <= q_cnt + (rsp_expect ? 4'd1 : 4'd0);
                end
            end
        end
    end
endmodule
