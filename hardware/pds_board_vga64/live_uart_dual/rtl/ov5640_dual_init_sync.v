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
    parameter integer FRAME_SYNC  = 0, // legacy bench only when zero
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
    input wire vsync1, vsync2,
    output reg flip_verified,
    output reg [1:0] first_bad_bus,
    output reg [15:0] first_bad_addr,
    output reg [7:0] first_expected, first_actual,
    output reg [1:0] retry_count,
    // The same physical SCCB master owns the bus during runtime VTS updates.
    input wire vts_valid, vts_eye,
    input wire [15:0] vts_value,
    output wire vts_ready,
    output reg vts_done, vts_failed,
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
        S_DONE       = 5'd22,
        S_WAIT_FRAME = 5'd23,
        S_VTS_WAIT   = 5'd24;
    reg [2:0] vs1, vs2;
    reg [1:0] frames1, frames2;
    reg [15:0] vts_latched;
    reg flip_error;
    wire edge1 = vs1[1] && !vs1[2];
    wire edge2 = vs2[1] && !vs2[2];
    always @(posedge clk) begin
        if (rst) begin vs1<=0; vs2<=0; end
        else begin vs1<={vs1[1:0],vsync1}; vs2<={vs2[1:0],vsync2}; end
    end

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
    assign vts_ready = (st==S_DONE) && init_done && ae_locked && !vts_failed;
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
            frames1<=0; frames2<=0; retry_count<=0;
            first_bad_bus<=0; first_bad_addr<=0; first_expected<=0; first_actual<=0;
            flip_error<=0; flip_verified<=0; vts_done<=0; vts_failed<=0; vts_latched<=0;
        end else begin
            req_valid <= 1'b0;
            req_we    <= 1'b0;
            vts_done <= 0;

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
                        case (FRAME_SYNC ? {1'b0,sync_step[2:0]} : sync_step % 5)
                            0: begin got_rb = rsp_rdata[7:0] & 8'h0F; exp_rb = ae_e0; end
                            1: begin got_rb = rsp_rdata[7:0];         exp_rb = ae_e1; end
                            2: begin got_rb = rsp_rdata[7:0];         exp_rb = ae_e2; end
                            3: begin got_rb = rsp_rdata[7:0] & 8'h03; exp_rb = ae_g0; end
                            5: begin got_rb=rsp_rdata[7:0]&8'h03; exp_rb=8'h03; end
                            6: begin got_rb=rsp_rdata[7:0]&8'h06; exp_rb=8'h06; end
                            7: begin got_rb=rsp_rdata[7:0]&8'h06; exp_rb=8'h00; end
                            default: begin got_rb = rsp_rdata[7:0];   exp_rb = ae_g1; end
                        endcase
                        if (got_rb != exp_rb) begin
                            if (first_bad_bus==0) begin
                                first_bad_bus<=cur_bus; first_bad_addr<=xfer_sub;
                                first_expected<=exp_rb; first_actual<=got_rb;
                            end
                            if (FRAME_SYNC && sync_step[2:0]>=6) flip_error<=1;
                            else begin
                            rb_err       <= 1'b1;
                            sync_err     <= 1'b1;
                            end
                            err_flags[3] <= 1'b1;
                        end
                    end else if (phase==8 && rsp_rdata[7:0] !=
                        ((sync_step==5) ? vts_latched[15:8] : vts_latched[7:0])) begin
                        vts_failed<=1; err_flags[3]<=1;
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
                            phase <= 7; cur_bus <= 1; sync_step <= 0;
                            frames1<=0; frames2<=0; delay_cnt<=0;
                            st <= FRAME_SYNC ? S_WAIT_FRAME : S_SYNC_LOAD;
                        end
                    end else if (phase==8) begin
                        if (last_nack || last_to || vts_failed) begin
                            vts_failed<=1; ae_locked<=0; vts_done<=1; st<=S_DONE;
                        end else if (sync_step==6) begin
                            vts_done<=1; st<=S_DONE;
                        end else begin
                            sync_step<=sync_step+1'b1;
                            delay_cnt<=0;
                            st<=(sync_step==4) ? S_VTS_WAIT : S_SYNC_LOAD;
                        end
                    end else begin
                        if (last_nack || last_to) begin
                            sync_err<=1;
                            if (cur_bus==1) cam1_ok<=0; else cam2_ok<=0;
                        end
                        if (sync_step < (FRAME_SYNC ? 15 : 9)) begin
                            sync_step<=sync_step+1'b1;
                            if (sync_step==(FRAME_SYNC ? 7 : 4)) cur_bus<=2;
                            st<=S_SYNC_LOAD;
                        end else if (FRAME_SYNC && rb_err && retry_count<2 &&
                                     !bus1_err && !bus2_err && !last_nack && !last_to && !err_flags[2]) begin
                            // Retry the whole held group using the original master settings.
                            retry_count<=retry_count+1'b1;
                            phase<=4; sync_step<=0; cur_bus<=1; rb_err<=0; sync_err<=0;
                            flip_error<=0; err_flags[3]<=0; st<=S_SYNC_LOAD;
                        end else begin
                            flip_verified<=FRAME_SYNC && !flip_error && !bus1_err && !bus2_err &&
                                           !err_flags[2] && !last_nack && !last_to;
                            ae_locked<=cam1_ok && cam2_ok && !bus1_err && !bus2_err && !sync_err &&
                                       !rb_err && !last_nack && !last_to;
                            init_done<=1; st<=S_DONE;
                        end
                    end
                end

                S_WAIT_FRAME: begin
                    if (edge1 && frames1!=2) frames1<=frames1+1'b1;
                    if (edge2 && frames2!=2) frames2<=frames2+1'b1;
                    delay_cnt<=delay_cnt+1'b1;
                    if (frames1==2 && frames2==2) st<=S_SYNC_LOAD;
                    else if (delay_cnt>=CLK_FREQ/3) begin
                        err_flags[2]<=1; ae_locked<=0; init_done<=1; st<=S_DONE;
                    end
                end
                S_VTS_WAIT: begin
                    delay_cnt<=delay_cnt+1'b1;
                    if ((cur_bus==1 && edge1)||(cur_bus==2 && edge2)) st<=S_SYNC_LOAD;
                    else if (delay_cnt>=CLK_FREQ/3) begin
                        vts_done<=1; vts_failed<=1; ae_locked<=0; err_flags[2]<=1; st<=S_DONE;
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
                    end else if (phase==8) begin
                        xfer_rd<=sync_step>=5;
                        case(sync_step)
                            0: begin xfer_sub<=16'h3212; xfer_wdat<=0; end
                            1,5: begin xfer_sub<=16'h380E; xfer_wdat<=vts_latched[15:8]; end
                            2,6: begin xfer_sub<=16'h380F; xfer_wdat<=vts_latched[7:0]; end
                            3: begin xfer_sub<=16'h3212; xfer_wdat<=8'h10; end
                            default: begin xfer_sub<=16'h3212; xfer_wdat<=8'hA0; end
                        endcase
                    end else begin
                        // Phase 7: Readback verify 5 bytes on Bus 1 (0..4) and Bus 2 (5..9)
                        xfer_rd   <= 1'b1;
                        xfer_wdat <= 8'h00;
                        case (FRAME_SYNC ? {1'b0,sync_step[2:0]} : sync_step % 5)
                            0: xfer_sub <= 16'h3500;
                            1: xfer_sub <= 16'h3501;
                            2: xfer_sub <= 16'h3502;
                            3: xfer_sub <= 16'h350A;
                            5: xfer_sub <= 16'h3503;
                            6: xfer_sub <= 16'h3820;
                            7: xfer_sub <= 16'h3821;
                            default: xfer_sub <= 16'h350B;
                        endcase
                    end
                    st <= S_XFER_STAT;
                end

                S_DONE: begin
                    init_done<=1;
                    if (FRAME_SYNC && vts_valid && vts_ready) begin
                        if ({ae_e0[3:0],ae_e1,ae_e2}>={vts_value,4'd0}) begin
                            vts_failed<=1; vts_done<=1; ae_locked<=0;
                        end else begin
                            phase<=8; sync_step<=0; vts_latched<=vts_value;
                            cur_bus<=vts_eye ? 2 : 1; st<=S_SYNC_LOAD;
                        end
                    end
                end
                default: st <= S_DONE;
            endcase
        end
    end
endmodule
