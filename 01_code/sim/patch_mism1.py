p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    s = s.replace(old, new, 1)

# 1) E2 no longer checks misalignment
rep("""    wire exc_misaligned = e1_valid && (e1_mem_ren || e1_mem_we) && !mem_stall &&
                          ((e1_funct3 == 3'b001 && ex_result[0]) ||
                           (e1_funct3 == 3'b010 && ex_result[1:0] != 2'b00));
    wire exc_any        = exc_ecall || exc_ebreak || exc_illegal || exc_misaligned;""",
    """    wire exc_any        = exc_ecall || exc_ebreak || exc_illegal;""", "exc_any")

rep("""    wire [31:0] trap_cause = exc_illegal    ? 32'd2 :
                             exc_misaligned ? (e1_mem_we ? 32'd6 : 32'd4) :
                             exc_ebreak     ? 32'd3 :
                             exc_ecall      ? 32'd11 : 32'h8000_0007;
    wire [31:0] trap_tval  = exc_illegal    ? e1_inst :
                             exc_misaligned ? ex_result : 32'b0;""",
    """    wire [31:0] trap_cause = exc_illegal ? 32'd2 :
                             exc_ebreak  ? 32'd3 :
                             exc_ecall   ? 32'd11 : 32'h8000_0007;
    wire [31:0] trap_tval  = exc_illegal ? e1_inst : 32'b0;

    // misaligned load/store is detected in M1 from the registered address
    wire [31:0] em_pc = em_pc4 - 32'd4;
    wire        miss_m1 = em_valid && (em_mem_ren || em_mem_we) &&
                          ((em_funct3 == 3'b001 && em_alu[0]) ||
                           (em_funct3 == 3'b010 && em_alu[1:0] != 2'b00));
    wire        trap_m1 = miss_m1 && !redirect_r && !flush_reg;
    wire        trap_e2 = (exc_any || irq_taken) && !redirect_r && !trap_m1;""", "trap cause")

rep("    wire trap           = (exc_any || irq_taken) && !redirect_r;",
    "    wire trap           = trap_m1 || trap_e2;", "trap")

# 2) trap payload uses the M1 fields for a misaligned trap
rep("""            trap_epc_r   <= e1_pc;
            trap_cause_r <= trap_cause;
            trap_tval_r  <= trap_tval;
            trap_irq_r   <= irq_taken;""",
    """            trap_epc_r   <= trap_m1 ? em_pc : e1_pc;
            trap_cause_r <= trap_m1 ? (em_mem_we ? 32'd6 : 32'd4) : trap_cause;
            trap_tval_r  <= trap_m1 ? em_alu : trap_tval;
            trap_irq_r   <= irq_taken;""", "payload")

# 3) memory stage: no request / no writeback for a misaligned access
rep("        dbus_req_valid = em_mem && !bus_busy && !load_wait;",
    "        dbus_req_valid = em_mem && !bus_busy && !load_wait && !miss_m1;", "dbus req")

rep("""                    mw_valid  <= em_valid && !em_mem_we;
                    mw_alu    <= em_alu;""",
    """                    mw_valid  <= em_valid && !em_mem_we && !trap_m1;
                    mw_alu    <= em_alu;""", "mw valid")

rep("""                if (em_is_store && !bus_busy) bus_busy <= 1'b1;""",
    """                if (em_is_store && !bus_busy && !miss_m1) bus_busy <= 1'b1;""", "store issue")

open(p, "w").write(s)
print("misaligned trap moved to M1")
