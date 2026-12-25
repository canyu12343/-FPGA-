//=============================================================================
// i2c_master.v -- byte level I2C / SCCB master with a 32-bit register interface
//                  100 kHz / 400 kHz, START / repeated START / STOP, ACK / NACK
//                  one open drain engine, three selectable bus ports
//-----------------------------------------------------------------------------
// Purpose
//   Register level I2C controller for configuring OV5640 stereo cameras (SCCB)
//   and for talking to any other I2C device on the board (e.g. the HDMI TX
//   chip).  The CPU only writes a small command register and polls; it never
//   moves individual bytes.
//
// Register map (word offsets from the byte base 0x1000_5000)
//   0x00 CTRL   RW  [0]   GO     start a transaction (self clearing)
//                   [1]   RD     0 = write, 1 = read
//                   [2]   SPEED  0 = 100 kHz, 1 = 400 kHz
//                   [4:3] BUS    pad pair 0/1/2 (3 = reserved, behaves as 0)
//                   [6:5] SUBLEN number of sub-address bytes, 0/1/2 (3 -> 2)
//                   [7]   NODATA 1 = address phase only (bus probe)
//                   [8]   ABORT  1 = force STOP and release the bus
//   0x04 STATUS RW1C[0] BUSY  engine busy
//                   [1]   DONE  transaction finished (write 1 to clear)
//                   [2]   NACK  some byte was not acknowledged (write 1 clear)
//                   [6:3] STATE engine state (debug)
//                   [8]   SDAI  raw SDA level of the selected bus
//                   [9]   SCLI  raw SCL level of the selected bus
//   0x08 ADDR   RW  [7:0] slave address, 7 bit address in [7:1] (e.g. 0x78)
//   0x0C SUB    RW  [15:0] register / sub address
//   0x10 WDATA  RW  [7:0]  byte to write
//   0x14 RDATA  RO  [7:0]  byte read, valid after DONE
//   0x18 DIV    RW  [15:0] quarter bit divider override, 0 = use SPEED value
//
// Frame formats (all generated automatically)
//   write  : S  ADDR+W  A  SUBH  A  SUBL  A  DATA  A  P
//   read   : S  ADDR+W  A  SUBH  A  SUBL  A  Sr  ADDR+R  A  DATA  N  P
//   probe  : S  ADDR+W  A/N  P
//
// Timing
//   One SCL period is 5 quarter steps (3 low, 2 high) so that both 100 kHz
//   standard mode (tLOW >= 4.7 us, tHIGH >= 4.0 us) and 400 kHz fast mode
//   (tLOW >= 1.3 us, tHIGH >= 0.6 us) are met with margin:
//     100 kHz : QDIV = 223 ->  99.98 kHz, tLOW 6.00 us, tHIGH 4.00 us
//     400 kHz : QDIV =  56 -> 398.1  kHz, tLOW 1.51 us, tHIGH 1.01 us
//   (numbers for CLK_FREQ = 111.48 MHz; DIV register can override)
//
// Notes
//   - pads are open drain: 1 = released (external / internal pull-up), 0 = low
//   - SCL clock stretching by a slave is not supported (OV5640 / SCCB never
//     stretches); a stuck bus can be recovered with CTRL.ABORT
//   - no interrupt output yet: the control core polls STATUS.DONE
//=============================================================================
module i2c_master #(
    parameter integer CLK_FREQ = 111480000
)(
    input  wire        clk,
    input  wire        rst,        // synchronous, active high
    // register slave port: one cycle request pulse, read data next cycle
    input  wire        req_valid,
    input  wire        req_we,
    input  wire [4:0]  req_addr,   // word index inside the 0x5000 block
    input  wire [31:0] req_wdata,
    output reg  [31:0] rsp_rdata,
    // open drain pads
    inout  wire [2:0]  scl,
    inout  wire [2:0]  sda
);

    // ------------------------------------------------------------------
    // quarter bit dividers: QDIV = CLK_FREQ / (5 * SCL_FREQ)
    // ------------------------------------------------------------------
    localparam [15:0] QDIV_100K = (CLK_FREQ +   250000) /   500000;
    localparam [15:0] QDIV_400K = (CLK_FREQ +  1000000) /  2000000;

    // register word addresses
    localparam [2:0] A_CTRL = 3'd0, A_STAT = 3'd1, A_ADDR = 3'd2, A_SUB = 3'd3,
                     A_WDAT = 3'd4, A_RDAT = 3'd5, A_DIV  = 3'd6;

    // engine states
    localparam [3:0] ST_IDLE   = 4'd0,
                     ST_START1 = 4'd1,
                     ST_START2 = 4'd2,
                     ST_L1     = 4'd3,
                     ST_L2     = 4'd4,
                     ST_L3     = 4'd5,
                     ST_H1     = 4'd6,
                     ST_H2     = 4'd7,
                     ST_NEXT   = 4'd8,
                     ST_RS1    = 4'd9,
                     ST_RS2    = 4'd10,
                     ST_RS3    = 4'd11,
                     ST_SP1    = 4'd12,
                     ST_SP2    = 4'd13,
                     ST_SP3    = 4'd14,
                     ST_END    = 4'd15;

    // transaction step kinds
    localparam [2:0] K_ADDRW  = 3'd0,
                     K_SUB    = 3'd1,
                     K_RSTART = 3'd2,
                     K_ADDRR  = 3'd3,
                     K_RXDATA = 3'd4,
                     K_TXDATA = 3'd5,
                     K_STOP   = 3'd6;

    // ------------------------------------------------------------------
    // register file
    // ------------------------------------------------------------------
    reg  [8:0]  ctrl_r;       // {ABORT, NODATA, SUBLEN, BUS, SPEED, RD}
    reg  [7:0]  addr_r;
    reg  [15:0] sub_r;
    reg  [7:0]  wdata_r;
    reg  [7:0]  rdata_r;
    reg  [15:0] div_r;
    reg         busy;
    reg         done_f;
    reg         nack_f;

    // latched command
    reg         rd_r;
    reg         spd_r;
    reg  [1:0]  bus_r;
    reg  [1:0]  nsub_r;
    reg         nodata_r;

    // engine
    reg  [3:0]  st;
    reg  [15:0] qt;
    reg  [3:0]  bitc;
    reg  [7:0]  shreg;
    reg         dir_rx;
    reg         scl_h;        // 1 = release (high), 0 = drive low
    reg         sda_h;        // 1 = release (high), 0 = drive low
    reg  [2:0]  kind;
    reg  [1:0]  sub_left;
    reg         ack_nack_r;
    reg         nack_acc;

    // ------------------------------------------------------------------
    // pad tri-state drivers
    // ------------------------------------------------------------------
    assign scl[0] = (bus_r == 2'd0 && scl_h == 1'b0) ? 1'b0 : 1'bz;
    assign scl[1] = (bus_r == 2'd1 && scl_h == 1'b0) ? 1'b0 : 1'bz;
    assign scl[2] = (bus_r == 2'd2 && scl_h == 1'b0) ? 1'b0 : 1'bz;
    assign sda[0] = (bus_r == 2'd0 && sda_h == 1'b0) ? 1'b0 : 1'bz;
    assign sda[1] = (bus_r == 2'd1 && sda_h == 1'b0) ? 1'b0 : 1'bz;
    assign sda[2] = (bus_r == 2'd2 && sda_h == 1'b0) ? 1'b0 : 1'bz;

    wire scl_raw = scl[bus_r];
    wire sda_raw = sda[bus_r];

    // the pads are asynchronous to the core clock: synchronise before use
    // (the protocol is quasi static, so two clocks of delay are irrelevant)
    reg [1:0] scl_sync, sda_sync;
    always @(posedge clk) begin
        if (rst) begin
            scl_sync <= 2'b11;
            sda_sync <= 2'b11;
        end else begin
            scl_sync <= {scl_sync[0], scl_raw};
            sda_sync <= {sda_sync[0], sda_raw};
        end
    end
    wire scl_i = scl_sync[1];
    wire sda_i = sda_sync[1];

    // ------------------------------------------------------------------
    // register interface
    // ------------------------------------------------------------------
    wire        wr  = req_valid &&  req_we;
    wire        rdv = req_valid && !req_we;
    wire [2:0]  idx = req_addr[2:0];

    wire [15:0] qdiv_eff = (div_r != 16'd0) ? div_r
                                            : (spd_r ? QDIV_400K : QDIV_100K);
    wire        tick     = (qt == (qdiv_eff - 16'd1));

    wire        go    = wr && (idx == A_CTRL) && req_wdata[0] && !busy;
    wire        abort = wr && (idx == A_CTRL) && req_wdata[8] && busy;

    always @(posedge clk) begin
        if (rst)
            rsp_rdata <= 32'd0;
        else if (rdv) begin
            case (idx)
              A_CTRL: rsp_rdata <= {23'd0, ctrl_r};
              A_STAT: rsp_rdata <= {22'd0, scl_i, sda_i, 1'b0, st, nack_f, done_f, busy};
              A_ADDR: rsp_rdata <= {24'd0, addr_r};
              A_SUB:  rsp_rdata <= {16'd0, sub_r};
              A_WDAT: rsp_rdata <= {24'd0, wdata_r};
              A_RDAT: rsp_rdata <= {24'd0, rdata_r};
              A_DIV:  rsp_rdata <= {16'd0, qdiv_eff};
              default: rsp_rdata <= 32'd0;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // byte sequencer: decides what follows the current byte
    // ------------------------------------------------------------------
    reg  [2:0] nx_kind;
    reg  [7:0] nx_shreg;
    reg  [1:0] nx_subleft;
    reg        nx_rx;

    always @* begin
        nx_kind    = K_STOP;
        nx_shreg   = shreg;
        nx_subleft = sub_left;
        nx_rx      = 1'b0;
        case (kind)
          K_ADDRW: begin
              if (ack_nack_r) begin
                  nx_kind = K_STOP;                       // no device answered
              end else if (nsub_r != 2'd0) begin
                  nx_kind    = K_SUB;
                  nx_subleft = nsub_r - 2'd1;
                  nx_shreg   = (nsub_r == 2'd2) ? sub_r[15:8] : sub_r[7:0];
              end else if (rd_r) begin
                  nx_kind = K_RSTART;
              end else if (nodata_r) begin
                  nx_kind = K_STOP;
              end else begin
                  nx_kind  = K_TXDATA;
                  nx_shreg = wdata_r;
              end
          end
          K_SUB: begin
              if (ack_nack_r) begin
                  nx_kind = K_STOP;
              end else if (sub_left != 2'd0) begin
                  nx_kind    = K_SUB;
                  nx_subleft = sub_left - 2'd1;
                  nx_shreg   = sub_r[7:0];
              end else if (rd_r) begin
                  nx_kind = K_RSTART;
              end else if (nodata_r) begin
                  nx_kind = K_STOP;
              end else begin
                  nx_kind  = K_TXDATA;
                  nx_shreg = wdata_r;
              end
          end
          K_ADDRR: begin
              if (ack_nack_r) begin
                  nx_kind = K_STOP;
              end else begin
                  nx_kind  = K_RXDATA;
                  nx_rx    = 1'b1;
                  nx_shreg = 8'd0;
              end
          end
          K_RXDATA: nx_kind = K_STOP;
          K_TXDATA: nx_kind = K_STOP;
          default:  nx_kind = K_STOP;
        endcase
    end

    // ------------------------------------------------------------------
    // engine
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            ctrl_r     <= 9'd0;
            addr_r     <= 8'h00;
            sub_r      <= 16'd0;
            wdata_r    <= 8'd0;
            rdata_r    <= 8'd0;
            div_r      <= 16'd0;
            busy       <= 1'b0;
            done_f     <= 1'b0;
            nack_f     <= 1'b0;
            rd_r       <= 1'b0;
            spd_r      <= 1'b0;
            bus_r      <= 2'd0;
            nsub_r     <= 2'd0;
            nodata_r   <= 1'b0;
            st         <= ST_IDLE;
            qt         <= 16'd0;
            bitc       <= 4'd0;
            shreg      <= 8'd0;
            dir_rx     <= 1'b0;
            scl_h      <= 1'b1;
            sda_h      <= 1'b1;
            kind       <= K_ADDRW;
            sub_left   <= 2'd0;
            ack_nack_r <= 1'b0;
            nack_acc   <= 1'b0;
        end else begin
            // ---- register writes (always accepted) ----
            if (wr) begin
                if (idx == A_CTRL)
                    ctrl_r <= {req_wdata[8], req_wdata[7], req_wdata[6:5],
                               req_wdata[4:3], req_wdata[2], req_wdata[1]};
                else if (idx == A_ADDR)
                    addr_r <= req_wdata[7:0];
                else if (idx == A_SUB)
                    sub_r <= req_wdata[15:0];
                else if (idx == A_WDAT)
                    wdata_r <= req_wdata[7:0];
                else if (idx == A_DIV)
                    div_r <= req_wdata[15:0];
            end
            // ---- write-1-to-clear status bits ----
            if (wr && (idx == A_STAT)) begin
                if (req_wdata[1]) done_f <= 1'b0;
                if (req_wdata[2]) nack_f <= 1'b0;
            end

            // ---- start / abort / run ----
            if (go) begin
                rd_r     <= req_wdata[1];
                spd_r    <= req_wdata[2];
                bus_r    <= (req_wdata[4:3] == 2'd3) ? 2'd0 : req_wdata[4:3];
                nsub_r   <= (req_wdata[6:5] == 2'd3) ? 2'd2 : req_wdata[6:5];
                nodata_r <= req_wdata[7];
                busy     <= 1'b1;
                done_f   <= 1'b0;
                nack_f   <= 1'b0;
                nack_acc <= 1'b0;
                kind     <= K_ADDRW;
                sub_left <= 2'd0;
                bitc     <= 4'd0;
                shreg    <= {addr_r[7:1], 1'b0};
                dir_rx   <= 1'b0;
                scl_h    <= 1'b1;
                sda_h    <= 1'b1;
                st       <= ST_START1;
                qt       <= 16'd0;
            end else if (abort) begin
                scl_h <= 1'b0;
                sda_h <= 1'b0;
                st    <= ST_SP1;
                qt    <= 16'd0;
            end else if (busy) begin
                if (st == ST_NEXT) begin
                    // one cycle decision state, no quarter wait
                    qt <= 16'd0;
                    if (nx_kind == K_STOP) begin
                        scl_h <= 1'b0;
                        sda_h <= 1'b0;
                        st    <= ST_SP1;
                    end else if (nx_kind == K_RSTART) begin
                        // repeated start: the next byte is ADDR+R
                        kind     <= K_ADDRR;
                        shreg    <= {addr_r[7:1], 1'b1};
                        dir_rx   <= 1'b0;
                        sub_left <= 2'd0;
                        bitc     <= 4'd0;
                        scl_h    <= 1'b0;
                        sda_h    <= 1'b1;
                        st       <= ST_RS1;
                    end else begin
                        kind     <= nx_kind;
                        shreg    <= nx_shreg;
                        dir_rx   <= nx_rx;
                        sub_left <= nx_subleft;
                        bitc     <= 4'd0;
                        scl_h    <= 1'b0;
                        st       <= ST_L1;
                    end
                end else if (st == ST_END) begin
                    busy   <= 1'b0;
                    done_f <= 1'b1;
                    nack_f <= nack_acc;
                    scl_h  <= 1'b1;
                    sda_h  <= 1'b1;
                    st     <= ST_IDLE;
                end else if (tick) begin
                    qt <= 16'd0;
                    case (st)
                      // ---------------- start condition ----------------
                      ST_START1: begin
                          sda_h <= 1'b0;              // SDA falls while SCL high
                          st    <= ST_START2;
                      end
                      ST_START2: begin
                          scl_h <= 1'b0;              // SCL falls, SDA still low
                          st    <= ST_L1;
                      end
                      // ---------------- one data / ack bit ----------------
                      ST_L1: begin
                          sda_h <= dir_rx ? 1'b1
                                          : ((bitc == 4'd8) ? 1'b1 : shreg[7]);
                          st    <= ST_L2;
                      end
                      ST_L2: st <= ST_L3;
                      ST_L3: begin
                          scl_h <= 1'b1;
                          st    <= ST_H1;
                      end
                      ST_H1: st <= ST_H2;
                      ST_H2: begin
                          if (bitc != 4'd8) begin
                              if (dir_rx) shreg <= {shreg[6:0], sda_i};
                              else        shreg <= {shreg[6:0], 1'b0};
                              bitc  <= bitc + 4'd1;
                              scl_h <= 1'b0;
                              st    <= ST_L1;
                          end else begin
                              // ack bit finished; sample at the end of tHIGH
                              if (dir_rx) begin
                                  ack_nack_r <= 1'b0;   // master always sends NACK
                                  rdata_r    <= shreg;
                              end else begin
                                  ack_nack_r <= sda_i;
                                  if (sda_i) nack_acc <= 1'b1;
                              end
                              scl_h <= 1'b0;
                              st    <= ST_NEXT;
                          end
                      end
                      // ---------------- repeated start ----------------
                      ST_RS1: begin
                          scl_h <= 1'b1;
                          st    <= ST_RS2;
                      end
                      ST_RS2: begin
                          sda_h <= 1'b0;              // SDA falls while SCL high
                          st    <= ST_RS3;
                      end
                      ST_RS3: begin
                          scl_h <= 1'b0;
                          st    <= ST_L1;
                      end
                      // ---------------- stop condition ----------------
                      ST_SP1: begin
                          scl_h <= 1'b1;
                          st    <= ST_SP2;
                      end
                      ST_SP2: begin
                          sda_h <= 1'b1;              // SDA rises while SCL high
                          st    <= ST_SP3;
                      end
                      ST_SP3: st <= ST_END;
                      default: st <= ST_END;
                    endcase
                end else begin
                    qt <= qt + 16'd1;
                end
            end
        end
    end

endmodule
