//=============================================================================
// vis_regs.v -- vision pipeline register window (soft core <-> FPGA pipeline)
//-----------------------------------------------------------------------------
// Purpose
//   The control core must configure the stereo pipeline and read back a few
//   results without ever touching pixels.  This block is that window: the CPU
//   side is a plain register slave on the SoC data bus (base 0x1000_6000), the
//   pipeline side is a bundle of named signals (config out, status in), which is
//   the natural interface for an RTL pipeline module.
//
//   Direction of each register is enforced in hardware:
//     CFG    : CPU writes, pipeline reads   (quasi static, latch before use)
//     STATUS : pipeline drives, CPU reads   (DONE/OVERFLOW are sticky, W1C)
//
// Register map (32 bit words, byte base 0x1000_6000)
//   0x00 ID          RO  0x56495331 "VIS1"
//   0x04 CTRL        RW  [0]START(self clear) [1]SOFT_RESET(self clear)
//                        [2]CONT [3]MODE(0=disparity 1=depth)
//   0x08 DISP_RANGE  RW  [7:0]   disparity search range (0..95)
//   0x0C WIN_SIZE    RW  [3:0]   aggregation window (3/5/7/9/11)
//   0x10 THRESH      RW  [15:0]  matching / uniqueness threshold
//   0x14 ROI_X0      RW  [15:0]
//   0x18 ROI_Y0      RW  [15:0]
//   0x1C ROI_X1      RW  [15:0]
//   0x20 ROI_Y1      RW  [15:0]
//   0x24 IMG_W       RW  [15:0]  default 640
//   0x28 IMG_H       RW  [15:0]  default 480
//   0x2C SCRATCH0    RW  (CPU self test)
//   0x30 SCRATCH1    RW  (CPU self test)
//   0x34..0x3C       RO  0
//   0x40 STATUS      RO  [0]BUSY [1]DONE(sticky,W1C) [2]OVERFLOW(sticky,W1C)
//                        [8]PRESENT (pipeline instantiated)
//   0x44 FRAME_CNT   RO  [31:0] frames completed by the pipeline
//   0x48 DISP0       RO  [9:0]  disparity of the first / centre point
//   0x4C DEPTH0      RO  [31:0] depth of that point, millimetres
//   0x50 INVALID_CNT RO  [31:0] invalid pixels of the last frame
//   0x54 PIX_CNT     RO  [31:0] valid pixels of the last frame
//   0x58 LINE_CNT    RO  [15:0] lines received of the current frame
//   0x5C START_CNT   RO  [31:0] number of START commands seen (window counter)
//   0x60 CAM2_FRAME  RO  [31:0] frame counter of the second camera
//   0x64 SYNC_ERR    RO  [31:0] stereo frame sync error counter
//   0x68 GRAB_SUM    RO  [31:0] byte sum of the last frame written to the store
//   0x6C GRAB_BYTES  RO  [18:0] bytes written for that frame
//   0x70 FRM_BEATS   RO  [31:0] 32 byte beats written to the DDR3 frame memory
//   0x80 LB_ADDR     RW  [12:0] {row[2:0], col[9:0]} line buffer read address
//   0x84 LB_DATA     RO  [7:0]  byte at LB_ADDR (registered read)
//   0x88 ROW_ADDR    RW  [27:0] DDR3 byte address of the row to fetch
//   0x8C ROW_SEL     RW  [2:0]  which of the seven row buffers to fill
//   0x90 ROW_CTRL    W   [0]    GO
//   0x94 ROW_STAT    RO  [1:0]  {DONE, BUSY}
//   0x98 MATCH_CTRL  W   [0]    GO: start the Census matcher over the two frames
//   0x9C MATCH_STAT  RO  [1:0]  {DONE, BUSY}
//   0xA0 MATCH_LBASE RW  [27:0] left image base in DDR3 (default 0x000000)
//   0xA4 MATCH_RBASE RW  [27:0] right image base (default 0x200000)
//   0xA8 MATCH_DBASE RW  [27:0] disparity map base (default 0x400000)
//
// Notes
//   - word writes only (wstrb is not decoded), the CPU driver uses sw/lw
//   - DONE / OVERFLOW are cleared by writing STATUS with the bit set (W1C),
//     which also keeps the read-modify-write idiom simple for software
//   - no interrupt: the CPU polls STATUS
//=============================================================================
module vis_regs #(
    parameter [31:0] ID_VALUE = 32'h56495331      // "VIS1"
)(
    input  wire        clk,
    input  wire        rst,           // synchronous, active high
    // ------------------------------------------------------------------
    // CPU register slave port: one cycle request pulse, read data next cycle
    // ------------------------------------------------------------------
    input  wire        req_valid,
    input  wire        req_we,
    input  wire [5:0]  req_addr,      // word index inside the 128 byte window
    input  wire [31:0] req_wdata,
    output reg  [31:0] rsp_rdata,
    // ------------------------------------------------------------------
    // configuration to the vision pipeline (quasi static)
    // ------------------------------------------------------------------
    output reg  [7:0]  cfg_disp_range,
    output reg  [3:0]  cfg_win_size,
    output reg  [15:0] cfg_thresh,
    output reg  [15:0] cfg_roi_x0,
    output reg  [15:0] cfg_roi_y0,
    output reg  [15:0] cfg_roi_x1,
    output reg  [15:0] cfg_roi_y1,
    output reg  [15:0] cfg_img_w,
    output reg  [15:0] cfg_img_h,
    output reg         cfg_cont,
    output reg         cfg_mode,
    output reg         start_pulse,   // one clk pulse per START command
    output reg         reset_pulse,   // one clk pulse per SOFT_RESET command
    // ------------------------------------------------------------------
    // status from the vision pipeline
    // ------------------------------------------------------------------
    input  wire        st_present,    // tie 1 once the pipeline is instantiated
    input  wire        st_busy,
    input  wire        st_done,       // one clk pulse per finished frame
    input  wire        st_overflow,   // one clk pulse when a frame is dropped
    input  wire [31:0] st_frame_cnt,
    input  wire [9:0]  st_disp0,
    input  wire [31:0] st_depth0,
    input  wire [31:0] st_invalid_cnt,
    input  wire [31:0] st_pix_cnt,
    input  wire [15:0] st_line_cnt,
    input  wire [31:0] st_frame_cnt2,   // second camera frame counter
    input  wire [31:0] st_sync_err,      // stereo frame sync error counter
    // frame store (grabber results + CPU read back window)
    input  wire [31:0] st_frame_sum,     // byte sum of the last grabbed frame
    input  wire [31:0] st_grab_bytes,    // bytes written for the last frame
    input  wire [31:0] st_frm_beats,     // 32 byte beats written to DDR3
    // line buffer + row fetch
    output wire [2:0]  lb_row,
    output wire [9:0]  lb_col,
    input  wire [7:0]  lb_data,
    output wire [27:0] row_addr,
    output wire [2:0]  row_sel,
    output wire        row_go,
    input  wire        row_busy,
    input  wire        row_done,
    // Census matcher control / status (toggle handshake to the core clock)
    output reg         m_go_tog,
    input  wire        m_busy,
    input  wire        m_done_tog,
    output wire [27:0] m_lbase,
    output wire [27:0] m_rbase,
    output wire [27:0] m_dbase
);

    // word indices
    localparam [5:0] W_ID     = 6'd0,
                     W_CTRL   = 6'd1,
                     W_DRANGE = 6'd2,
                     W_WIN    = 6'd3,
                     W_THRESH = 6'd4,
                     W_ROIX0  = 6'd5,
                     W_ROIY0  = 6'd6,
                     W_ROIX1  = 6'd7,
                     W_ROIY1  = 6'd8,
                     W_IMGW   = 6'd9,
                     W_IMGH   = 6'd10,
                     W_SCR0   = 6'd11,
                     W_SCR1   = 6'd12,
                     W_STAT   = 6'd16,
                     W_FRAME  = 6'd17,
                     W_DISP0  = 6'd18,
                     W_DEPTH0 = 6'd19,
                     W_INVAL  = 6'd20,
                     W_PIX    = 6'd21,
                     W_LINE   = 6'd22,
                     W_START  = 6'd23,
                     W_FRM2   = 6'd24,
                     W_SYNC   = 6'd25,
                     W_GSUM   = 6'd26,
                     W_GBYTES = 6'd27,
                     W_BEATS  = 6'd28,
                     W_LBADDR = 6'd32,
                     W_LBDATA = 6'd33,
                     W_ROWADR = 6'd34,
                     W_ROWSEL = 6'd35,
                     W_ROWCTL = 6'd36,
                     W_ROWST  = 6'd37,
                     W_MCTRL  = 6'd38,
                     W_MSTAT  = 6'd39,
                     W_LBASE  = 6'd40,
                     W_RBASE  = 6'd41,
                     W_DBASE  = 6'd42;

    reg [31:0] scratch0, scratch1;
    reg [31:0] start_cnt;
    reg [12:0] lb_addr_r;         // {row[2:0], col[9:0]}
    reg [27:0] row_addr_r;
    reg [2:0]  row_sel_r;
    reg        row_go_r;
    reg [1:0]  m_busy_s;
    reg [2:0]  m_done_s;
    reg        m_done_f;
    reg [27:0] lbase_r, rbase_r, dbase_r;
    assign m_lbase = lbase_r;
    assign m_rbase = rbase_r;
    assign m_dbase = dbase_r;

    assign lb_row   = lb_addr_r[12:10];
    assign lb_col   = lb_addr_r[9:0];
    assign row_addr = row_addr_r;
    assign row_sel  = row_sel_r;
    assign row_go   = row_go_r;

    reg        done_f;        // sticky frame-done flag
    reg        ovf_f;         // sticky overflow flag

    wire        wr  = req_valid &&  req_we;
    wire        rdv = req_valid && !req_we;

    // ------------------------------------------------------------------
    // read port (data captured on the request cycle, like uart/gpio/i2c)
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst)
            rsp_rdata <= 32'd0;
        else if (rdv) begin
            case (req_addr)
              W_ID:     rsp_rdata <= ID_VALUE;
              W_CTRL:   rsp_rdata <= {28'd0, cfg_mode, cfg_cont, 2'b00};
              W_DRANGE: rsp_rdata <= {24'd0, cfg_disp_range};
              W_WIN:    rsp_rdata <= {28'd0, cfg_win_size};
              W_THRESH: rsp_rdata <= {16'd0, cfg_thresh};
              W_ROIX0:  rsp_rdata <= {16'd0, cfg_roi_x0};
              W_ROIY0:  rsp_rdata <= {16'd0, cfg_roi_y0};
              W_ROIX1:  rsp_rdata <= {16'd0, cfg_roi_x1};
              W_ROIY1:  rsp_rdata <= {16'd0, cfg_roi_y1};
              W_IMGW:   rsp_rdata <= {16'd0, cfg_img_w};
              W_IMGH:   rsp_rdata <= {16'd0, cfg_img_h};
              W_SCR0:   rsp_rdata <= scratch0;
              W_SCR1:   rsp_rdata <= scratch1;
              W_STAT:   rsp_rdata <= {23'd0, st_present, 5'd0,
                                      ovf_f, done_f, st_busy};
              W_FRAME:  rsp_rdata <= st_frame_cnt;
              W_DISP0:  rsp_rdata <= {22'd0, st_disp0};
              W_DEPTH0: rsp_rdata <= st_depth0;
              W_INVAL:  rsp_rdata <= st_invalid_cnt;
              W_PIX:    rsp_rdata <= st_pix_cnt;
              W_LINE:   rsp_rdata <= {16'd0, st_line_cnt};
              W_START:  rsp_rdata <= start_cnt;
              W_FRM2:   rsp_rdata <= st_frame_cnt2;
              W_SYNC:   rsp_rdata <= st_sync_err;
              W_GSUM:   rsp_rdata <= st_frame_sum;
              W_GBYTES: rsp_rdata <= st_grab_bytes;
              W_BEATS:  rsp_rdata <= st_frm_beats;
              W_LBADDR: rsp_rdata <= {19'd0, lb_addr_r};
              W_LBDATA: rsp_rdata <= {24'd0, lb_data};
              W_ROWADR: rsp_rdata <= row_addr_r;
              W_ROWSEL: rsp_rdata <= {29'd0, row_sel_r};
              W_ROWST:  rsp_rdata <= {30'd0, row_done, row_busy};
              W_MCTRL:  rsp_rdata <= 32'd0;
              W_MSTAT:  rsp_rdata <= {30'd0, m_done_f, m_busy_s[1]};
              W_LBASE:  rsp_rdata <= {4'd0, lbase_r};
              W_RBASE:  rsp_rdata <= {4'd0, rbase_r};
              W_DBASE:  rsp_rdata <= {4'd0, dbase_r};
              default:  rsp_rdata <= 32'd0;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // write port + command decoding
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            cfg_disp_range <= 8'd63;
            cfg_win_size   <= 4'd7;
            cfg_thresh     <= 16'h0800;
            cfg_roi_x0     <= 16'd0;
            cfg_roi_y0     <= 16'd0;
            cfg_roi_x1     <= 16'd639;
            cfg_roi_y1     <= 16'd479;
            cfg_img_w      <= 16'd640;
            cfg_img_h      <= 16'd480;
            cfg_cont       <= 1'b0;
            cfg_mode       <= 1'b0;
            start_pulse    <= 1'b0;
            reset_pulse    <= 1'b0;
            scratch0       <= 32'd0;
            scratch1       <= 32'd0;
            start_cnt      <= 32'd0;
            lb_addr_r      <= 13'd0;
            row_addr_r     <= 28'd0;
            row_sel_r      <= 3'd0;
            row_go_r       <= 1'b0;
            m_go_tog       <= 1'b0;
            m_busy_s       <= 2'd0;
            m_done_s       <= 3'd0;
            m_done_f       <= 1'b0;
            lbase_r        <= 28'h00_0000;
            rbase_r        <= 28'h20_0000;
            dbase_r        <= 28'h40_0000;
            done_f         <= 1'b0;
            ovf_f          <= 1'b0;
        end else begin
            row_go_r <= 1'b0;
            start_pulse <= 1'b0;

            // matcher status crossing (core clock -> register clock)
            m_busy_s <= {m_busy_s[0], m_busy};
            m_done_s <= {m_done_s[1:0], m_done_tog};
            if (m_done_s[2] ^ m_done_s[1])
                m_done_f <= 1'b1;
            reset_pulse <= 1'b0;

            // status flags from the pipeline
            if (st_done)     done_f <= 1'b1;
            if (st_overflow) ovf_f  <= 1'b1;

            if (wr) begin
                case (req_addr)
                  W_CTRL: begin
                      cfg_cont <= req_wdata[2];
                      cfg_mode <= req_wdata[3];
                      if (req_wdata[0]) begin
                          start_pulse <= 1'b1;
                          start_cnt   <= start_cnt + 32'd1;
                      end
                      if (req_wdata[1]) begin
                          reset_pulse <= 1'b1;
                          done_f      <= 1'b0;
                          ovf_f       <= 1'b0;
                      end
                  end
                  W_DRANGE: cfg_disp_range <= req_wdata[7:0];
                  W_WIN:    cfg_win_size   <= req_wdata[3:0];
                  W_THRESH: cfg_thresh     <= req_wdata[15:0];
                  W_ROIX0:  cfg_roi_x0     <= req_wdata[15:0];
                  W_ROIY0:  cfg_roi_y0     <= req_wdata[15:0];
                  W_ROIX1:  cfg_roi_x1     <= req_wdata[15:0];
                  W_ROIY1:  cfg_roi_y1     <= req_wdata[15:0];
                  W_IMGW:   cfg_img_w      <= req_wdata[15:0];
                  W_IMGH:   cfg_img_h      <= req_wdata[15:0];
                  W_LBADDR: lb_addr_r      <= req_wdata[12:0];
                  W_ROWADR: row_addr_r     <= req_wdata[27:0];
                  W_ROWSEL: row_sel_r      <= req_wdata[2:0];
                  W_ROWCTL: row_go_r       <= req_wdata[0];
                  W_LBASE:  lbase_r        <= req_wdata[27:0];
                  W_RBASE:  rbase_r        <= req_wdata[27:0];
                  W_DBASE:  dbase_r        <= req_wdata[27:0];
                  W_MCTRL: begin
                      if (req_wdata[0]) begin
                          m_go_tog <= ~m_go_tog;
                          m_done_f <= 1'b0;
                      end
                  end
                  W_SCR0:   scratch0       <= req_wdata;
                  W_SCR1:   scratch1       <= req_wdata;
                  W_STAT: begin                        // write 1 to clear
                      if (req_wdata[1]) done_f <= 1'b0;
                      if (req_wdata[2]) ovf_f  <= 1'b0;
                  end
                  default: ;                           // ID / reserved: ignored
                endcase
            end
        end
    end

endmodule
