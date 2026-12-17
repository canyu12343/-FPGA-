//=============================================================================
// ov5640_dual_init.v -- Pure Verilog-2001 Dual OV5640 SCCB Auto-Initializer
// Programs CAM1 (bus 1) and CAM2 (bus 2) at 100 kHz using verified i2c_master
//=============================================================================
module ov5640_dual_init #(
    parameter integer CLK_FREQ    = 27000000,
    parameter integer POR_CYCLES  = 675000,   // 25 ms @ 27 MHz
    parameter integer RST_CYCLES  = 270000,   // 10 ms @ 27 MHz after 0x3008=0x82
    parameter integer WAIT_CYCLES = 2700000   // 100 ms @ 27 MHz AE/PLL settle
)(
    input  wire       clk,
    input  wire       rst,
    inout  wire [2:0] i2c_scl,
    inout  wire [2:0] i2c_sda,
    output reg        cam1_ok,
    output reg        cam2_ok,
    output reg        init_done
);
    localparam [8:0] ROM_LEN = 9'd260;

    // i2c_master interface
    reg         req_valid;
    reg         req_we;
    reg  [4:0]  req_addr;
    reg  [31:0] req_wdata;
    wire [31:0] rsp_rdata;

    i2c_master #(
        .CLK_FREQ(CLK_FREQ)
    ) u_i2c (
        .clk       (clk),
        .rst       (rst),
        .req_valid (req_valid),
        .req_we    (req_we),
        .req_addr  (req_addr),
        .req_wdata (req_wdata),
        .rsp_rdata (rsp_rdata),
        .scl       (i2c_scl),
        .sda       (i2c_sda)
    );

    reg  [8:0]  rom_addr;
    wire [23:0] rom_data;
    ov5640_init_rom u_rom (
        .clk  (clk),
        .addr (rom_addr),
        .data (rom_data)
    );

    // State machine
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
        S_SETTLE     = 5'd20,
        S_DONE       = 5'd21;

    reg [4:0]  st;
    reg [23:0] delay_cnt;
    reg [1:0]  cur_bus;     // 2'd1 = CAM1, 2'd2 = CAM2
    reg [1:0]  phase;       // 0 = read 0x300A, 1 = read 0x300B, 2 = write ROM
    reg [15:0] xfer_sub;
    reg [7:0]  xfer_wdat;
    reg        xfer_rd;
    reg [7:0]  id_hi;
    reg [7:0]  id_lo;
    reg        last_nack;

    always @(posedge clk) begin
        if (rst) begin
            st        <= S_POR_WAIT;
            delay_cnt <= 24'd0;
            cur_bus   <= 2'd1;
            phase     <= 2'd0;
            rom_addr  <= 9'd0;
            req_valid <= 1'b0;
            req_we    <= 1'b0;
            req_addr  <= 5'd0;
            req_wdata <= 32'd0;
            xfer_sub  <= 16'd0;
            xfer_wdat <= 8'd0;
            xfer_rd   <= 1'b0;
            id_hi     <= 8'd0;
            id_lo     <= 8'd0;
            last_nack <= 1'b0;
            cam1_ok   <= 1'b0;
            cam2_ok   <= 1'b0;
            init_done <= 1'b0;
        end else begin
            req_valid <= 1'b0;
            req_we    <= 1'b0;

            case (st)
                S_POR_WAIT: begin
                    if (delay_cnt >= POR_CYCLES) begin
                        delay_cnt <= 24'd0;
                        cur_bus   <= 2'd1;
                        st        <= S_START_CAM;
                    end else begin
                        delay_cnt <= delay_cnt + 24'd1;
                    end
                end

                S_START_CAM: begin
                    phase    <= 2'd0;
                    rom_addr <= 9'd0;
                    id_hi    <= 8'd0;
                    id_lo    <= 8'd0;
                    st       <= S_IDH_SET;
                end

                S_IDH_SET: begin
                    xfer_sub  <= 16'h300A;
                    xfer_wdat <= 8'h00;
                    xfer_rd   <= 1'b1;
                    st        <= S_XFER_STAT;
                end

                S_IDL_SET: begin
                    xfer_sub  <= 16'h300B;
                    xfer_wdat <= 8'h00;
                    xfer_rd   <= 1'b1;
                    st        <= S_XFER_STAT;
                end

                S_ROM_WAIT: begin
                    // 1-cycle ROM latency
                    st <= S_ROM_LOAD;
                end

                S_ROM_LOAD: begin
                    xfer_sub  <= rom_data[23:8];
                    xfer_wdat <= rom_data[7:0];
                    xfer_rd   <= 1'b0;
                    st        <= S_XFER_STAT;
                end

                // Issue i2c_master register writes: STAT(W1C), ADDR, SUB, WDAT, CTRL(GO)
                S_XFER_STAT: begin
                    req_valid <= 1'b1;
                    req_we    <= 1'b1;
                    req_addr  <= 5'd1;      // A_STAT
                    req_wdata <= 32'h0000_0006; // clear DONE | NACK
                    st        <= S_XFER_ADDR;
                end

                S_XFER_ADDR: begin
                    req_valid <= 1'b1;
                    req_we    <= 1'b1;
                    req_addr  <= 5'd2;      // A_ADDR
                    req_wdata <= 32'h0000_0078; // OV5640 SCCB 0x78
                    st        <= S_XFER_SUB;
                end

                S_XFER_SUB: begin
                    req_valid <= 1'b1;
                    req_we    <= 1'b1;
                    req_addr  <= 5'd3;      // A_SUB
                    req_wdata <= {16'd0, xfer_sub};
                    st        <= S_XFER_WDAT;
                end

                S_XFER_WDAT: begin
                    req_valid <= 1'b1;
                    req_we    <= 1'b1;
                    req_addr  <= 5'd4;      // A_WDAT
                    req_wdata <= {24'd0, xfer_wdat};
                    st        <= S_XFER_GO;
                end

                S_XFER_GO: begin
                    // CTRL: [0]=GO, [1]=RD, [2]=SPEED(0=100kHz), [4:3]=BUS, [6:5]=SUBLEN(2)
                    req_valid <= 1'b1;
                    req_we    <= 1'b1;
                    req_addr  <= 5'd0;      // A_CTRL
                    req_wdata <= {25'd0, 2'd2, cur_bus, 1'b0, xfer_rd, 1'b1};
                    st        <= S_POLL_REQ;
                end

                S_POLL_REQ: begin
                    req_valid <= 1'b1;
                    req_we    <= 1'b0;
                    req_addr  <= 5'd1;      // A_STAT
                    st        <= S_POLL_WAIT;
                end

                S_POLL_WAIT: begin
                    // 1-cycle latency for i2c_master to latch rsp_rdata
                    st <= S_POLL_CHK;
                end

                S_POLL_CHK: begin
                    // rsp_rdata[0]=BUSY, [1]=DONE, [2]=NACK
                    if (!rsp_rdata[0] && rsp_rdata[1]) begin
                        last_nack <= rsp_rdata[2];
                        if (xfer_rd)
                            st <= S_RD_REQ;
                        else
                            st <= S_AFTER_XFER;
                    end else begin
                        st <= S_POLL_REQ;
                    end
                end

                S_RD_REQ: begin
                    req_valid <= 1'b1;
                    req_we    <= 1'b0;
                    req_addr  <= 5'd5;      // A_RDAT
                    st        <= S_RD_WAIT;
                end

                S_RD_WAIT: begin
                    // 1-cycle latency for i2c_master to latch rsp_rdata
                    st <= S_RD_CAP;
                end

                S_RD_CAP: begin
                    if (phase == 2'd0)
                        id_hi <= rsp_rdata[7:0];
                    else
                        id_lo <= rsp_rdata[7:0];
                    st <= S_AFTER_XFER;
                end

                S_AFTER_XFER: begin
                    if (phase == 2'd0) begin
                        phase <= 2'd1;
                        st    <= S_IDL_SET;
                    end else if (phase == 2'd1) begin
                        if (!last_nack && id_hi == 8'h56 && id_lo == 8'h40) begin
                            if (cur_bus == 2'd1) cam1_ok <= 1'b1;
                            else                 cam2_ok <= 1'b1;
                        end
                        phase    <= 2'd2;
                        rom_addr <= 9'd0;
                        st       <= S_ROM_WAIT;
                    end else begin
                        // After entry 1 (0x3008 = 0x82 soft reset), wait 10ms
                        if (rom_addr == 9'd1) begin
                            rom_addr  <= 9'd2;
                            delay_cnt <= 24'd0;
                            st        <= S_SOFT_DELAY;
                        end else if (rom_addr + 9'd1 < ROM_LEN) begin
                            rom_addr <= rom_addr + 9'd1;
                            st       <= S_ROM_WAIT;
                        end else begin
                            st <= S_NEXT_CAM;
                        end
                    end
                end

                S_SOFT_DELAY: begin
                    if (delay_cnt >= RST_CYCLES) begin
                        delay_cnt <= 24'd0;
                        st        <= S_ROM_WAIT;
                    end else begin
                        delay_cnt <= delay_cnt + 24'd1;
                    end
                end

                S_NEXT_CAM: begin
                    if (cur_bus == 2'd1) begin
                        cur_bus <= 2'd2;
                        st      <= S_START_CAM;
                    end else begin
                        delay_cnt <= 24'd0;
                        st        <= S_SETTLE;
                    end
                end

                S_SETTLE: begin
                    if (delay_cnt >= WAIT_CYCLES) begin
                        init_done <= 1'b1;
                        st        <= S_DONE;
                    end else begin
                        delay_cnt <= delay_cnt + 24'd1;
                    end
                end

                S_DONE: begin
                    init_done <= 1'b1;
                end

                default: st <= S_DONE;
            endcase
        end
    end
endmodule
