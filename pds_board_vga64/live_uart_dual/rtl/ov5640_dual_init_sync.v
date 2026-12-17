//=============================================================================
// ov5640_dual_init_sync.v -- v5 P0.4 Dual OV5640 Initializer + Hardware 180-deg
// Flip (0x3820=0x47, 0x3821=0x01) + Fault-Checked Master-Slave Group-0 AE Lock
//-----------------------------------------------------------------------------
// v5 Hardening:
//   - Checks ACK (rsp_rdata[2]) and per-transaction timeout on EVERY I2C xfer
//   - Coordinated Group-0 atomic sequence:
//       1) Bus 1: Group-0 Hold (0x3212=0x00) -> 0x3503=0x03 + 5 AE/AGC regs -> Hold End (0x10)
//       2) Bus 2: Group-0 Hold (0x3212=0x00) -> 0x3503=0x03 + 5 AE/AGC regs -> Hold End (0x10)
//       3) Coordinated Launch: Bus 1 0x3212=0xA0, immediately Bus 2 0x3212=0xA0
//       4) Readback verify all 5 AE/AGC bytes on BOTH Bus 1 & Bus 2!
//   - Any NACK, timeout, or readback mismatch on EITHER eye forces ae_locked=0!
//=============================================================================
module ov5640_dual_init_sync #(
    parameter integer CLK_FREQ    = 27000000,
    parameter integer POR_CYCLES  = 675000,    // 25 ms @ 27 MHz
    parameter integer RST_CYCLES  = 270000,    // 10 ms @ 27 MHz after 0x3008=0x82
    parameter integer AE_CYCLES   = 10800000,  // 400 ms @ 27 MHz AE convergence
    parameter integer I2C_TIMEOUT = 270000     // 10 ms per I2C transaction
)(
    input  wire       clk,
    input  wire       rst,
    inout  wire [2:0] i2c_scl,
    inout  wire [2:0] i2c_sda,
    output reg        cam1_ok,
    output reg        cam2_ok,
    output reg        ae_locked,
    output reg        init_done,
    output reg  [3:0] err_flags   // [3]=rb_mismatch, [2]=timeout, [1]=cam2_nack, [0]=cam1_nack
);
    localparam [8:0] ROM_LEN = 9'd260;

    reg         req_valid, req_we;
    reg  [4:0]  req_addr;
    reg  [31:0] req_wdata;
    wire [31:0] rsp_rdata;

    i2c_master #(.CLK_FREQ(CLK_FREQ)) u_i2c (
        .clk(clk), .rst(rst),
        .req_valid(req_valid), .req_we(req_we),
        .req_addr(req_addr), .req_wdata(req_wdata),
        .rsp_rdata(rsp_rdata), .scl(i2c_scl), .sda(i2c_sda)
    );

    reg  [8:0]  rom_addr;
    wire [23:0] rom_data;
    ov5640_init_rom_v4 u_rom (
        .clk(clk), .addr(rom_addr), .data(rom_data)
    );

    localparam [4:0]
        S_POR_WAIT   = 5'd0,
        S_START_CAM  = 5'd1,
        S_IDH_SET    = 5'd2,
        S_IDL_SET    = 5'd3,
        S_ROM_WAIT   = 5'd4,
        S_ROM_LOAD   = 5'd5,
        S_XFER_STAT  = 5'd6,
        S_XFER_ADDR  = 5'd7,
        S_XFER_SUB   = 5'd8,
        S_XFER_WDAT  = 5'd9,
        S_XFER_GO    = 5'd10,
        S_POLL_REQ   = 5'd11,
        S_POLL_WAIT  = 5'd12,
        S_POLL_CHK   = 5'd13,
        S_RD_REQ     = 5'd14,
        S_RD_WAIT    = 5'd15,
        S_RD_CAP     = 5'd16,
        S_AFTER_XFER = 5'd17,
        S_SOFT_DELAY = 5'd18,
        S_NEXT_CAM   = 5'd19,
        S_AE_SETTLE  = 5'd20,
        S_SYNC_LOAD  = 5'd21,
        S_DONE       = 5'd22;

    // Phases:
    //   0: IDH read
    //   1: IDL read
    //   2: ROM write (0..ROM_LEN-1)
    //   3: Read CAM1 converged 5 AE/AGC regs
    //   4: Bus 1 Group-0 hold + 0x3503 + 5 regs + hold end (8 writes)
    //   5: Bus 2 Group-0 hold + 0x3503 + 5 regs + hold end (8 writes)
    //   6: Coordinated Group-0 launch (step 0 -> Bus 1 0xA0, step 1 -> Bus 2 0xA0)
    //   7: Readback verify 5 regs on Bus 1 (steps 0..4) then Bus 2 (steps 5..9)
    reg [4:0]  st;
    reg [25:0] delay_cnt;
    reg [23:0] to_cnt;
    reg [1:0]  cur_bus;
    reg [3:0]  phase;
    reg [3:0]  sync_step;
    reg [15:0] xfer_sub;
    reg [7:0]  xfer_wdat;
    reg        xfer_rd;
    reg [7:0]  id_hi, id_lo;
    reg        last_nack, last_to;
    reg        bus1_err, bus2_err, sync_err, rb_err;
    reg [7:0]  ae_e0, ae_e1, ae_e2, ae_g0, ae_g1;

    reg [7:0]  exp_rb;
    reg [7:0]  got_rb;

    always @(posedge clk) begin
        if (rst) begin
            st <= S_POR_WAIT; delay_cnt <= 26'd0; to_cnt <= 24'd0; cur_bus <= 2'd1;
            phase <= 4'd0; sync_step <= 4'd0; rom_addr <= 9'd0;
            req_valid <= 1'b0; req_we <= 1'b0; req_addr <= 5'd0; req_wdata <= 32'd0;
            xfer_sub <= 16'd0; xfer_wdat <= 8'd0; xfer_rd <= 1'b0;
            id_hi <= 8'd0; id_lo <= 8'd0; last_nack <= 1'b0; last_to <= 1'b0;
            bus1_err <= 1'b0; bus2_err <= 1'b0; sync_err <= 1'b0; rb_err <= 1'b0;
            ae_e0 <= 8'h00; ae_e1 <= 8'h18; ae_e2 <= 8'h00; ae_g0 <= 8'h00; ae_g1 <= 8'h20;
            cam1_ok <= 1'b0; cam2_ok <= 1'b0; ae_locked <= 1'b0; init_done <= 1'b0;
            err_flags <= 4'd0;
        end else begin
            req_valid <= 1'b0;
            req_we    <= 1'b0;

            case (st)
                S_POR_WAIT: begin
                    if (delay_cnt >= POR_CYCLES) begin
                        delay_cnt <= 26'd0; cur_bus <= 2'd1; st <= S_START_CAM;
                    end else delay_cnt <= delay_cnt + 26'd1;
                end

                S_START_CAM: begin
                    phase <= 4'd0; rom_addr <= 9'd0; id_hi <= 8'd0; id_lo <= 8'd0;
                    st <= S_IDH_SET;
                end

                S_IDH_SET: begin xfer_sub <= 16'h300A; xfer_wdat <= 8'h00; xfer_rd <= 1'b1; st <= S_XFER_STAT; end
                S_IDL_SET: begin xfer_sub <= 16'h300B; xfer_wdat <= 8'h00; xfer_rd <= 1'b1; st <= S_XFER_STAT; end
                S_ROM_WAIT: st <= S_ROM_LOAD;
                S_ROM_LOAD: begin xfer_sub <= rom_data[23:8]; xfer_wdat <= rom_data[7:0]; xfer_rd <= 1'b0; st <= S_XFER_STAT; end

                S_XFER_STAT: begin
                    req_valid <= 1'b1; req_we <= 1'b1; req_addr <= 5'd1; req_wdata <= 32'h0000_0006;
                    to_cnt <= 24'd0; last_nack <= 1'b0; last_to <= 1'b0;
                    st <= S_XFER_ADDR;
                end
                S_XFER_ADDR: begin req_valid <= 1'b1; req_we <= 1'b1; req_addr <= 5'd2; req_wdata <= 32'h0000_0078; st <= S_XFER_SUB; end
                S_XFER_SUB:  begin req_valid <= 1'b1; req_we <= 1'b1; req_addr <= 5'd3; req_wdata <= {16'd0, xfer_sub}; st <= S_XFER_WDAT; end
                S_XFER_WDAT: begin req_valid <= 1'b1; req_we <= 1'b1; req_addr <= 5'd4; req_wdata <= {24'd0, xfer_wdat}; st <= S_XFER_GO; end
                S_XFER_GO:   begin req_valid <= 1'b1; req_we <= 1'b1; req_addr <= 5'd0; req_wdata <= {25'd0, 2'd2, cur_bus, 1'b0, xfer_rd, 1'b1}; st <= S_POLL_REQ; end

                S_POLL_REQ:  begin req_valid <= 1'b1; req_we <= 1'b0; req_addr <= 5'd1; st <= S_POLL_WAIT; end
                S_POLL_WAIT: begin
                    to_cnt <= to_cnt + 24'd1;
                    st <= S_POLL_CHK;
                end
                S_POLL_CHK: begin
                    if (!rsp_rdata[0] && rsp_rdata[1]) begin
                        last_nack <= rsp_rdata[2];
                        last_to   <= 1'b0;
                        if (rsp_rdata[2]) begin
                            if (cur_bus == 2'd1) begin bus1_err <= 1'b1; err_flags[0] <= 1'b1; end
                            else                 begin bus2_err <= 1'b1; err_flags[1] <= 1'b1; end
                            if (phase >= 4'd3) sync_err <= 1'b1;
                        end
                        st <= (xfer_rd && !rsp_rdata[2]) ? S_RD_REQ : S_AFTER_XFER;
                    end else if (to_cnt >= I2C_TIMEOUT) begin
                        last_to   <= 1'b1;
                        last_nack <= 1'b1;
                        err_flags[2] <= 1'b1;
                        if (cur_bus == 2'd1) bus1_err <= 1'b1;
                        else                 bus2_err <= 1'b1;
                        sync_err <= 1'b1;
                        st <= S_AFTER_XFER;
                    end else begin
                        to_cnt <= to_cnt + 24'd1;
                        st <= S_POLL_REQ;
                    end
                end

                S_RD_REQ:  begin req_valid <= 1'b1; req_we <= 1'b0; req_addr <= 5'd5; st <= S_RD_WAIT; end
                S_RD_WAIT: st <= S_RD_CAP;
                S_RD_CAP: begin
                    if (phase == 4'd0)      id_hi <= rsp_rdata[7:0];
                    else if (phase == 4'd1) id_lo <= rsp_rdata[7:0];
                    else if (phase == 4'd3) begin
                        case (sync_step)
                            4'd0: ae_e0 <= rsp_rdata[7:0] & 8'h0F;
                            4'd1: ae_e1 <= rsp_rdata[7:0];
                            4'd2: ae_e2 <= rsp_rdata[7:0];
                            4'd3: ae_g0 <= rsp_rdata[7:0] & 8'h03;
                            4'd4: ae_g1 <= rsp_rdata[7:0];
                            default: ;
                        endcase
                    end else if (phase == 4'd7) begin
                        // Readback verification of all 5 exposure/gain bytes!
                        case (sync_step % 5)
                            0: begin got_rb = rsp_rdata[7:0] & 8'h0F; exp_rb = ae_e0; end
                            1: begin got_rb = rsp_rdata[7:0];         exp_rb = ae_e1; end
                            2: begin got_rb = rsp_rdata[7:0];         exp_rb = ae_e2; end
                            3: begin got_rb = rsp_rdata[7:0] & 8'h03; exp_rb = ae_g0; end
                            default: begin got_rb = rsp_rdata[7:0];   exp_rb = ae_g1; end
                        endcase
                        if (got_rb != exp_rb) begin
                            rb_err       <= 1'b1;
                            sync_err     <= 1'b1;
                            err_flags[3] <= 1'b1;
                        end
                    end
                    st <= S_AFTER_XFER;
                end

                S_AFTER_XFER: begin
                    if (phase == 4'd0) begin
                        if (last_nack || last_to) begin
                            // IDH failed: abort this bus cleanly and move to next bus!
                            st <= S_NEXT_CAM;
                        end else begin
                            phase <= 4'd1; st <= S_IDL_SET;
                        end
                    end else if (phase == 4'd1) begin
                        if (!last_nack && !last_to && id_hi == 8'h56 && id_lo == 8'h40) begin
                            if (cur_bus == 2'd1) cam1_ok <= 1'b1;
                            else                 cam2_ok <= 1'b1;
                            phase <= 4'd2; rom_addr <= 9'd0; st <= S_ROM_WAIT;
                        end else begin
                            if (cur_bus == 2'd1) bus1_err <= 1'b1;
                            else                 bus2_err <= 1'b1;
                            st <= S_NEXT_CAM;
                        end
                    end else if (phase == 4'd2) begin
                        if (last_nack || last_to) begin
                            // Any ROM write NACK/timeout revokes that camera's OK flag!
                            if (cur_bus == 2'd1) cam1_ok <= 1'b0;
                            else                 cam2_ok <= 1'b0;
                            st <= S_NEXT_CAM;
                        end else if (rom_addr == 9'd1) begin
                            rom_addr <= 9'd2; delay_cnt <= 26'd0; st <= S_SOFT_DELAY;
                        end else if (rom_addr + 9'd1 < ROM_LEN) begin
                            rom_addr <= rom_addr + 9'd1; st <= S_ROM_WAIT;
                        end else st <= S_NEXT_CAM;
                    end else if (phase == 4'd3) begin
                        if (last_nack || last_to) begin
                            sync_err  <= 1'b1;
                            cam1_ok   <= 1'b0;
                            ae_locked <= 1'b0;
                            init_done <= 1'b1;
                            st        <= S_DONE;
                        end else if (sync_step < 4'd4) begin
                            sync_step <= sync_step + 4'd1; st <= S_SYNC_LOAD;
                        end else begin
                            phase <= 4'd4; cur_bus <= 2'd1; sync_step <= 4'd0; st <= S_SYNC_LOAD;
                        end
                    end else if (phase == 4'd4) begin
                        if (last_nack || last_to) begin
                            sync_err <= 1'b1; cam1_ok <= 1'b0;
                        end
                        if (sync_step < 4'd7) begin
                            sync_step <= sync_step + 4'd1; st <= S_SYNC_LOAD;
                        end else begin
                            phase <= 4'd5; cur_bus <= 2'd2; sync_step <= 4'd0; st <= S_SYNC_LOAD;
                        end
                    end else if (phase == 4'd5) begin
                        if (last_nack || last_to) begin
                            sync_err <= 1'b1; cam2_ok <= 1'b0;
                        end
                        if (sync_step < 4'd7) begin
                            sync_step <= sync_step + 4'd1; st <= S_SYNC_LOAD;
                        end else begin
                            phase <= 4'd6; cur_bus <= 2'd1; sync_step <= 4'd0; st <= S_SYNC_LOAD;
                        end
                    end else if (phase == 4'd6) begin
                        if (last_nack || last_to) begin
                            sync_err <= 1'b1;
                            if (cur_bus == 2'd1) cam1_ok <= 1'b0;
                            else                 cam2_ok <= 1'b0;
                        end
                        if (sync_step == 4'd0) begin
                            cur_bus <= 2'd2; sync_step <= 4'd1; st <= S_SYNC_LOAD;
                        end else begin
                            phase <= 4'd7; cur_bus <= 2'd1; sync_step <= 4'd0; st <= S_SYNC_LOAD;
                        end
                    end else begin
                        // Phase 7: 10-step readback (0..4 Bus 1, 5..9 Bus 2)
                        if (last_nack || last_to) begin
                            sync_err <= 1'b1;
                            if (cur_bus == 2'd1) cam1_ok <= 1'b0;
                            else                 cam2_ok <= 1'b0;
                        end
                        if (sync_step < 4'd9) begin
                            sync_step <= sync_step + 4'd1;
                            cur_bus   <= (sync_step == 4'd4) ? 2'd2 : cur_bus;
                            st        <= S_SYNC_LOAD;
                        end else begin
                            ae_locked <= cam1_ok && cam2_ok && !bus1_err && !bus2_err && !sync_err && !rb_err && !last_nack && !last_to;
                            init_done <= 1'b1;
                            st        <= S_DONE;
                        end
                    end
                end

                S_SOFT_DELAY: begin
                    if (delay_cnt >= RST_CYCLES) begin
                        delay_cnt <= 26'd0; st <= S_ROM_WAIT;
                    end else delay_cnt <= delay_cnt + 26'd1;
                end

                S_NEXT_CAM: begin
                    if (cur_bus == 2'd1) begin
                        cur_bus <= 2'd2; st <= S_START_CAM;
                    end else if (cam1_ok && cam2_ok) begin
                        delay_cnt <= 26'd0; st <= S_AE_SETTLE;
                    end else begin
                        // Either camera failed ID/ROM: NEVER claim ae_locked!
                        ae_locked <= 1'b0;
                        init_done <= 1'b1;
                        st        <= S_DONE;
                    end
                end

                S_AE_SETTLE: begin
                    if (delay_cnt >= AE_CYCLES) begin
                        delay_cnt <= 26'd0;
                        phase     <= 4'd3;
                        cur_bus   <= 2'd1;
                        sync_step <= 4'd0;
                        st        <= S_SYNC_LOAD;
                    end else delay_cnt <= delay_cnt + 26'd1;
                end

                S_SYNC_LOAD: begin
                    if (phase == 4'd3) begin
                        xfer_rd <= 1'b1; xfer_wdat <= 8'h00;
                        case (sync_step)
                            4'd0: xfer_sub <= 16'h3500;
                            4'd1: xfer_sub <= 16'h3501;
                            4'd2: xfer_sub <= 16'h3502;
                            4'd3: xfer_sub <= 16'h350A;
                            default: xfer_sub <= 16'h350B;
                        endcase
                    end else if (phase == 4'd4 || phase == 4'd5) begin
                        xfer_rd <= 1'b0;
                        case (sync_step)
                            4'd0: begin xfer_sub <= 16'h3212; xfer_wdat <= 8'h00; end // Group 0 Hold Start
                            4'd1: begin xfer_sub <= 16'h3503; xfer_wdat <= 8'h03; end // Manual AE + AGC Lock
                            4'd2: begin xfer_sub <= 16'h3500; xfer_wdat <= ae_e0; end
                            4'd3: begin xfer_sub <= 16'h3501; xfer_wdat <= ae_e1; end
                            4'd4: begin xfer_sub <= 16'h3502; xfer_wdat <= ae_e2; end
                            4'd5: begin xfer_sub <= 16'h350A; xfer_wdat <= ae_g0; end
                            4'd6: begin xfer_sub <= 16'h350B; xfer_wdat <= ae_g1; end
                            default: begin xfer_sub <= 16'h3212; xfer_wdat <= 8'h10; end // Group 0 Hold End
                        endcase
                    end else if (phase == 4'd6) begin
                        // Coordinated Group-0 Launch (Bus 1 then Bus 2 back-to-back!)
                        xfer_rd   <= 1'b0;
                        xfer_sub  <= 16'h3212;
                        xfer_wdat <= 8'hA0;
                    end else begin
                        // Phase 7: Readback verify 5 bytes on Bus 1 (0..4) and Bus 2 (5..9)
                        xfer_rd   <= 1'b1;
                        xfer_wdat <= 8'h00;
                        case (sync_step % 5)
                            0: xfer_sub <= 16'h3500;
                            1: xfer_sub <= 16'h3501;
                            2: xfer_sub <= 16'h3502;
                            3: xfer_sub <= 16'h350A;
                            default: xfer_sub <= 16'h350B;
                        endcase
                    end
                    st <= S_XFER_STAT;
                end

                S_DONE: init_done <= 1'b1;
                default: st <= S_DONE;
            endcase
        end
    end
endmodule
