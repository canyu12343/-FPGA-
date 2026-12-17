#!/usr/bin/env python3
# s5: 64-entry direct-mapped D-cache (async read, write-through), dmem range only.
#
# Baseline (CoreMark fixed-20): 24,040,885 cycles, mem_stall 5.7%, ld_stall 5.9%.
# On a hit the load completes in M1 (no bus wait, no mem_stall); misses go to the bus
# as before and fill the line. Stores are write-through and merge into a resident line.
#
# Timing note: no "E2 hit forwarding" (e1_b -> ALU -> cache read -> fwd was 13.2ns),
# and the fetch is decoupled from stalls to keep hazard logic off the pc path.
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) == 1, "NOT UNIQUE: " + tag
    s = s.replace(old, new, 1)

# ---------------- 1) declarations ----------------
rep("""    // ---------------- memory control ----------------
    reg        bus_busy;
    reg        load_wait;""",
    """    // ---------------- memory control ----------------
    reg        bus_busy;
    reg        load_wait;

    // ---------------- 64-entry direct-mapped D-cache (write-through) ----------------
    reg [31:0] dc_data  [0:63];
    reg [23:0] dc_tag   [0:63];
    reg        dc_valid [0:63];
    integer    dci;""", "cache decls")

# ---------------- 2) load data source ----------------
rep("""    reg [7:0]  ld_byte;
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
    end""",
    """    reg [7:0]  ld_byte;
    reg [15:0] ld_half;
    reg [31:0] ld_ext;
    always @* begin
        case (em_alu[1:0])
          2'd0: ld_byte = ld_word_em[7:0];
          2'd1: ld_byte = ld_word_em[15:8];
          2'd2: ld_byte = ld_word_em[23:16];
          default: ld_byte = ld_word_em[31:24];
        endcase
        ld_half = em_alu[1] ? ld_word_em[31:16] : ld_word_em[15:0];
        case (em_funct3)
          3'b000: ld_ext = {{24{ld_byte[7]}}, ld_byte};
          3'b001: ld_ext = {{16{ld_half[15]}}, ld_half};
          3'b010: ld_ext = ld_word_em;
          3'b100: ld_ext = {24'b0, ld_byte};
          3'b101: ld_ext = {16'b0, ld_half};
          default: ld_ext = 32'b0;
        endcase
    end""", "ld_ext")

# ---------------- 3) hit detection / mem_stall / bus gate / fwd condition ----------------
rep("""    wire       ld_rsp      = load_wait && dbus_rsp_valid;
    wire       mem_stall   = (em_is_load && !ld_rsp) || (em_is_store && bus_busy);""",
    """    wire       ld_rsp      = load_wait && dbus_rsp_valid;

    // ---- D-cache (M1 stage, address = em_alu) ----
    wire        dc_rng_em  = (em_alu[31:14] == 18'h04000) && (em_alu[13:2] != 12'hFFF);
    wire        dc_hit_em  = dc_valid[em_alu[7:2]] && (dc_tag[em_alu[7:2]] == em_alu[31:8]);
    wire        ld_hit     = em_is_load && dc_rng_em && dc_hit_em;
    wire [31:0] ld_word_em = ld_hit ? dc_data[em_alu[7:2]] : dbus_rsp_rdata;

    wire       mem_stall   = (em_is_load && !ld_hit && !ld_rsp) || (em_is_store && bus_busy);""",
    "cache hit wires")

rep("        dbus_req_valid = em_mem && !bus_busy && !load_wait;",
    "        dbus_req_valid = em_mem && !bus_busy && !load_wait && !ld_hit;   // no bus request on hit",
    "dbus req")

rep("    wire ld_fwd = ld_rsp && em_mem_ren && (em_rd != 0);",
    "    wire ld_fwd = (ld_rsp || ld_hit) && em_mem_ren && (em_rd != 0);", "ld_fwd")

# ---------------- 4) MEM stage ----------------
rep("""            if (load_wait) begin
                if (dbus_rsp_valid) begin
                    load_wait <= 1'b0;
                    bus_busy  <= 1'b0;
                    mw_valid  <= em_valid && !dbus_rsp_err;
                    mw_alu    <= em_alu;
                    mw_load   <= ld_ext;""",
    """            if (load_wait) begin
                if (dbus_rsp_valid) begin
                    load_wait <= 1'b0;
                    bus_busy  <= 1'b0;
                    mw_valid  <= em_valid && !dbus_rsp_err;
                    mw_alu    <= em_alu;
                    mw_load   <= ld_ext;
                    // fill on miss (dmem range only, excluding the cycle counter)
                    if (dc_rng_em) begin
                        dc_data [em_alu[7:2]] <= dbus_rsp_rdata;
                        dc_tag  [em_alu[7:2]] <= em_alu[31:8];
                        dc_valid[em_alu[7:2]] <= 1'b1;
                    end""", "fill")

rep("""            end else if (em_is_load) begin
                if (!bus_busy) begin
                    bus_busy  <= 1'b1;
                    load_wait <= 1'b1;
                end
            end else begin""",
    """            end else if (em_is_load && !ld_hit) begin
                if (!bus_busy) begin
                    bus_busy  <= 1'b1;
                    load_wait <= 1'b1;
                end
            end else begin""", "miss issue")

rep("""                    mw_valid  <= em_valid && !em_mem_we;
                    mw_alu    <= em_alu;
                    mw_load   <= 32'b0;""",
    """                    mw_valid  <= em_valid && !em_mem_we;
                    mw_alu    <= em_alu;
                    mw_load   <= ld_ext;      // load hit: data ready in M1""", "mw load")

# ---------------- 5) store: write-through + merge on hit ----------------
rep("            if (bus_busy && !load_wait && dbus_rsp_valid) bus_busy <= 1'b0;",
    """            if (bus_busy && !load_wait && dbus_rsp_valid) bus_busy <= 1'b0;

            // store hit: merge into the cache line (write-through keeps memory coherent)
            if (em_is_store && dc_rng_em && dc_hit_em && !bus_busy && !load_wait) begin
                dc_data[em_alu[7:2]] <= {
                    dbus_req_wstrb[3] ? dbus_req_wdata[31:24] : dc_data[em_alu[7:2]][31:24],
                    dbus_req_wstrb[2] ? dbus_req_wdata[23:16] : dc_data[em_alu[7:2]][23:16],
                    dbus_req_wstrb[1] ? dbus_req_wdata[15:8]  : dc_data[em_alu[7:2]][15:8],
                    dbus_req_wstrb[0] ? dbus_req_wdata[7:0]   : dc_data[em_alu[7:2]][7:0]};
            end""", "store merge")

# ---------------- 6) reset ----------------
rep("            for (i=0;i<32;i=i+1) regs[i]<=0;",
    "            for (i=0;i<32;i=i+1) regs[i]<=0;\n"
    "            for (dci=0;dci<64;dci=dci+1) dc_valid[dci]<=1'b0;", "reset valid")

# ---------------- 7) timing: decouple fetch from stalls ----------------
rep("        ibus_req_valid  = !rst && !flush_reg && !mem_stall && !ld_stall && q_space;",
    "        ibus_req_valid  = !rst && !flush_reg && q_space;   // timing: decouple from stalls",
    "req valid")

rep("""                rsp_expect <= ibus_req_valid && ibus_req_ready;
                if (!mem_stall) begin
                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);
                end""",
    """                rsp_expect <= ibus_req_valid && ibus_req_ready;
                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);
                end
                if (!mem_stall) begin""", "req capture")

open(dst, "w").write(s)
print("64-entry D-cache ->", dst)
