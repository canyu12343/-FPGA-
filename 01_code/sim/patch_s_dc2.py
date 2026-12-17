#!/usr/bin/env python3
# s6: 64-entry direct-mapped D-cache, but the array read is REGISTERED at end of E2.
#
# Why: reading the cache combinationally in M1 (addr = em_alu) put a 64:1 mux in front of
# the byte/half extract + forward mux -> +0.3ns on the critical path (setup -0.062 -> -0.320
# @111.48MHz). Instead, the address (ex_wb_value) is known at the END of E2, so read the
# array there and register it: dc_rdat / dc_hitr. In M1 the load data comes from a register,
# exactly like the baseline's dbus_rsp_rdata -> no timing cost, same 1-cycle hit latency.
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, tag, count=1):
    global s
    assert old in s, "NOT FOUND: " + tag
    assert s.count(old) >= 1, "NOT FOUND2: " + tag
    s = s.replace(old, new, count)

# ---------------- 1) declarations ----------------
rep("""    // ---------------- memory control ----------------
    reg        bus_busy;
    reg        load_wait;""",
    """    // ---------------- memory control ----------------
    reg        bus_busy;
    reg        load_wait;

    // ---------------- 64-entry direct-mapped D-cache (read registered at end of E2) ----
    reg [31:0] dc_data  [0:63];
    reg [23:0] dc_tag   [0:63];
    reg        dc_valid [0:63];
    reg [31:0] dc_rdat;
    reg        dc_hitr;
    integer    dci;""", "cache decls")

# ---------------- 2) load data source (registered cache word) ----------------
rep("""        case (em_alu[1:0])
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
        endcase""",
    """        case (em_alu[1:0])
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
        endcase""", "ld_ext")

# ---------------- 3) hit / stall / bus gate / fwd ----------------
rep("""    wire       ld_rsp      = load_wait && dbus_rsp_valid;
    wire       mem_stall   = (em_is_load && !ld_rsp) || (em_is_store && bus_busy);""",
    """    wire       ld_rsp      = load_wait && dbus_rsp_valid;

    // hit decision was made in E2 (dc_hitr) and applies to the instruction now in M1
    wire        ld_hit     = em_is_load && dc_hitr;
    wire [31:0] ld_word_em = ld_hit ? dc_rdat : dbus_rsp_rdata;

    wire       mem_stall   = (em_is_load && !ld_hit && !ld_rsp) || (em_is_store && bus_busy);""",
    "hit/stall")

rep("        dbus_req_valid = em_mem && !bus_busy && !load_wait;",
    "        dbus_req_valid = em_mem && !bus_busy && !load_wait && !ld_hit;   // no bus request on hit",
    "dbus req")

rep("    wire ld_fwd = ld_rsp && em_mem_ren && (em_rd != 0);",
    "    wire ld_fwd = (ld_rsp || ld_hit) && em_mem_ren && (em_rd != 0);", "ld_fwd")

# store merge (write side, uses M1 address directly - not on the load-critical path)
rep("""    always @* begin
        case (em_alu[1:0])""",
    """    // store merge / fill helpers (write side only)
    wire        dc_rng_em  = (em_alu[31:14] == 18'h04000) && (em_alu[13:2] != 12'hFFF);
    wire        dc_hit_em  = dc_valid[em_alu[7:2]] && (dc_tag[em_alu[7:2]] == em_alu[31:8]);

    always @* begin
        case (em_alu[1:0])""", "store helpers")

# ---------------- 4) MEM stage: hit completes in M1, fill on miss ----------------
rep("""                    mw_valid  <= em_valid && !dbus_rsp_err;
                    mw_alu    <= em_alu;
                    mw_load   <= ld_ext;""",
    """                    mw_valid  <= em_valid && !dbus_rsp_err;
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
    "            for (dci=0;dci<64;dci=dci+1) dc_valid[dci]<=1'b0;\n"
    "            dc_rdat<=0; dc_hitr<=0;", "reset valid")

# ---------------- 7) register the cache read at end of E2 (both advance paths) ----
rep("            end else if (ld_stall) begin\n                // E2 always advances into EM",
    """            end else if (ld_stall) begin
                // E2 always advances into EM
                dc_rdat  <= dc_data[ex_wb_value[7:2]];
                dc_hitr  <= (ex_wb_value[31:14] == 18'h04000) && (ex_wb_value[13:2] != 12'hFFF) &&
                            dc_valid[ex_wb_value[7:2]] && (dc_tag[ex_wb_value[7:2]] == ex_wb_value[31:8]);""",
    "E2 read (ld_stall)")

rep("""                // normal advance
                em_valid <= e1_valid && !trap && !do_mret;""",
    """                // normal advance
                // D-cache: address is ready at the end of E2 -> read array here (registered)
                dc_rdat  <= dc_data[ex_wb_value[7:2]];
                dc_hitr  <= (ex_wb_value[31:14] == 18'h04000) && (ex_wb_value[13:2] != 12'hFFF) &&
                            dc_valid[ex_wb_value[7:2]] && (dc_tag[ex_wb_value[7:2]] == ex_wb_value[31:8]);
                em_valid <= e1_valid && !trap && !do_mret;""",
    "E2 read (normal)")

open(dst, "w").write(s)
print("D-cache with E2-registered read ->", dst)
