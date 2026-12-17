//=============================================================================
// match_engine.v -- sequences the two line buffers and the Census matcher
//-----------------------------------------------------------------------------
//  Runs in the DDR3 core clock domain.  For every output row y it
//
//    1. keeps seven rows of the left image and seven of the right image in two
//       line_buf7 instances (rotating slot = row % 7; after the initial fill
//       only one new row per image is read per output row),
//    2. streams the seven row windows of both images column by column through
//       stereo_match (one column per clock),
//    3. packs the resulting disparities into 32 byte beats and pushes them to
//       the DDR3 engine as a third write stream (base = disp_base).
//
//  Only one row fetch runs at a time, so both share the single line read port
//  of ddr3_core.  img_w must be a multiple of 32 so that a beat never straddles
//  two rows.
//=============================================================================
module match_engine (
    input  wire          clk,
    input  wire          rst,
    // control
    input  wire          go_tog,
    input  wire [9:0]    img_w,
    input  wire [9:0]    img_h,
    input  wire [27:0]   left_base,
    input  wire [27:0]   right_base,
    input  wire [27:0]   disp_base,
    output reg           busy,
    output reg           done_tog,
    // DDR3 row read port (shared by the two row fetches)
    output wire          ln_req,
    output wire [27:0]   ln_addr,
    input  wire          ln_ack,
    input  wire [255:0]  ln_data,
    input  wire          ln_valid,
    // disparity beat stream to ddr3_core
    output wire          f3_valid,
    output wire [271:0]  f3_data,
    input  wire          f3_ready,
    input  wire          f3_busy
);
    // ---- go toggle synchroniser -------------------------------------
    reg [2:0] go_s;
    always @(posedge clk) begin
        if (rst) go_s <= 3'd0;
        else     go_s <= {go_s[1:0], go_tog};
    end
    wire go_evt = go_s[2] ^ go_s[1];

    // ---- state ------------------------------------------------------
    localparam [3:0] S_IDLE    = 4'd0,
                     S_FETCH_L = 4'd1,
                     S_WAIT_L  = 4'd2,
                     S_FETCH_R = 4'd3,
                     S_WAIT_R  = 4'd4,
                     S_SWEEP   = 4'd5,
                     S_DRAIN   = 4'd6,
                     S_NEXT    = 4'd7,
                     S_WAIT_F3 = 4'd8;

    reg [3:0]  st;
    reg [9:0]  w_r, h_r;
    reg [27:0] lb_r, rb_r, db_r;
    reg [9:0]  y_r;              // output row being processed
    reg [9:0]  frow;             // row being fetched
    reg [9:0]  last_row;         // last row fetched so far
    reg        init_phase;       // still doing the initial fill
    reg        side;             // 0 = left owns the read port
    reg [9:0]  sweep_c;          // column driven into the census windows
    reg [9:0]  ocnt;             // matcher out_valid counter in this sweep
    reg [3:0]  drain_cnt;
    reg [3:0]  wait_cnt;

    // running counters instead of frow*w and frow%7 (shorter paths)
    reg  [27:0] l_addr_r, r_addr_r;
    reg  [2:0]  slot_r;
    reg  [2:0]  rot_r;          // (y-3) mod 7

    // ---- row fetch x2 -----------------------------------------------
    reg         rf_start_l, rf_start_r;
    wire        rf_we_l, rf_we_r;
    wire [2:0]  rf_wrow_l, rf_wrow_r;
    wire [9:0]  rf_wcol_l, rf_wcol_r;
    wire [7:0]  rf_wdata_l, rf_wdata_r;
    wire        rf_req_l, rf_req_r;
    wire [27:0] rf_addr_l, rf_addr_r;
    wire        rf_done_l, rf_done_r;
    wire        rf_busy_l, rf_busy_r;

    row_fetch #(.W(1024), .AW(10)) u_rf_l (
        .clk(clk), .rst(rst),
        .start(rf_start_l), .base(l_addr_r), .row_sel(slot_r),
        .len(w_r),
        .rd_req(rf_req_l), .rd_addr(rf_addr_l), .rd_ack(ln_ack && (side == 1'b0)),
        .rd_data(ln_data), .rd_valid(ln_valid && (side == 1'b0)),
        .we(rf_we_l), .wrow(rf_wrow_l), .wcol(rf_wcol_l), .wdata(rf_wdata_l),
        .busy(rf_busy_l), .done(rf_done_l)
    );

    row_fetch #(.W(1024), .AW(10)) u_rf_r (
        .clk(clk), .rst(rst),
        .start(rf_start_r), .base(r_addr_r), .row_sel(slot_r),
        .len(w_r),
        .rd_req(rf_req_r), .rd_addr(rf_addr_r), .rd_ack(ln_ack && (side == 1'b1)),
        .rd_data(ln_data), .rd_valid(ln_valid && (side == 1'b1)),
        .we(rf_we_r), .wrow(rf_wrow_r), .wcol(rf_wcol_r), .wdata(rf_wdata_r),
        .busy(rf_busy_r), .done(rf_done_r)
    );

    assign ln_req  = (side == 1'b0) ? rf_req_l  : rf_req_r;
    assign ln_addr = (side == 1'b0) ? rf_addr_l : rf_addr_r;

    // ---- line buffers -----------------------------------------------
    wire [55:0] win_l, win_r;

    wire [7:0]  lb_l_data, lb_r_data;

    line_buf7 #(.W(1024), .AW(10)) u_lb_l (
        .clk(clk), .rst(rst),
        .we(rf_we_l), .wrow(rf_wrow_l), .wcol(rf_wcol_l), .wdata(rf_wdata_l),
        .rrow(3'd0), .rcol(10'd0), .rdata(lb_l_data),
        .wincol(sweep_c), .rot(rot_r), .window(win_l)
    );

    line_buf7 #(.W(1024), .AW(10)) u_lb_r (
        .clk(clk), .rst(rst),
        .we(rf_we_r), .wrow(rf_wrow_r), .wcol(rf_wcol_r), .wdata(rf_wdata_r),
        .rrow(3'd0), .rcol(10'd0), .rdata(lb_r_data),
        .wincol(sweep_c), .rot(rot_r), .window(win_r)
    );

    // ---- the matcher -------------------------------------------------
    wire [5:0]  m_disp;
    wire [11:0] m_cost;
    wire        m_valid;
    wire        sweep_valid = (st == S_SWEEP);

    stereo_match #(.DMAX(32), .DW(6)) u_match (
        .clk(clk), .rst(rst), .valid(sweep_valid),
        .win_l(win_l), .win_r(win_r),
        .disp(m_disp), .cost(m_cost), .out_valid(m_valid)
    );

    // ---- emit control: byte index inside the row ---------------------
    // the window output is registered, so the census centre is 4 pulses back
    wire [9:0] emit_col = ocnt - 10'd4;
    wire       emit_ok  = (ocnt >= 10'd4) && (emit_col < w_r);

    // ---- disparity packer + 32 deep beat FIFO ------------------------
    reg [255:0] pk_buf;
    reg [4:0]   pk_cnt;
    reg [13:0]  chunk_row;       // chunk index of the first beat of the row
    reg [13:0]  chunk_cur;

    reg [271:0] ff_mem [0:31];
    reg [4:0]   ff_wp, ff_rp;
    reg [5:0]   ff_cnt;
    wire        ff_full  = (ff_cnt == 6'd32);

    assign f3_valid = (ff_cnt != 6'd0);
    assign f3_data  = ff_mem[ff_rp];

    wire pk_beat = m_valid && emit_ok && (pk_cnt == 5'd31) && !ff_full;

    always @(posedge clk) begin
        if (rst) begin
            pk_buf <= 256'd0;
            pk_cnt <= 5'd0;
            chunk_cur <= 14'd0;
        end else if (st == S_NEXT)
            chunk_cur <= chunk_row + ({4'd0, w_r} >> 5);
        else if (st == S_IDLE && go_evt)
            chunk_cur <= 14'd0;
        else if (m_valid && emit_ok && (pk_cnt == 5'd31))
            chunk_cur <= chunk_cur + 14'd1;
        if (m_valid && emit_ok) begin
            pk_buf <= {2'b00, m_disp, pk_buf[255:8]};
            if (pk_cnt == 5'd31) begin
                pk_cnt <= 5'd0;
            end else begin
                pk_cnt <= pk_cnt + 5'd1;
            end
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            ff_wp <= 5'd0; ff_rp <= 5'd0; ff_cnt <= 6'd0;
        end else begin
            if (pk_beat) begin
                ff_mem[ff_wp] <= {2'd0, chunk_cur, pk_buf};
                ff_wp <= ff_wp + 5'd1;
            end
            if (f3_valid && f3_ready)
                ff_rp <= ff_rp + 5'd1;

            case ({pk_beat, f3_valid && f3_ready})
              2'b10: ff_cnt <= ff_cnt + 6'd1;
              2'b01: ff_cnt <= ff_cnt - 6'd1;
              default: ;
            endcase
        end
    end

    // ---- main state machine -------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            st <= S_IDLE; busy <= 1'b0; done_tog <= 1'b0;
            w_r <= 10'd0; h_r <= 10'd0;
            lb_r <= 28'd0; rb_r <= 28'd0; db_r <= 28'd0;
            y_r <= 10'd0; frow <= 10'd0; last_row <= 10'd0;
            init_phase <= 1'b0; side <= 1'b0;
            sweep_c <= 10'd0; ocnt <= 10'd0; drain_cnt <= 4'd0;
            wait_cnt <= 4'd0;
            l_addr_r <= 28'd0; r_addr_r <= 28'd0;
            slot_r <= 3'd0; rot_r <= 3'd4;
            rf_start_l <= 1'b0; rf_start_r <= 1'b0;
            chunk_row <= 14'd0;
        end else begin
            rf_start_l <= 1'b0;
            rf_start_r <= 1'b0;

            case (st)
              S_IDLE: begin
                  if (go_evt) begin
                      w_r   <= img_w;
                      h_r   <= img_h;
                      lb_r  <= left_base;
                      rb_r  <= right_base;
                      l_addr_r <= left_base;
                      r_addr_r <= right_base;
                      slot_r <= 3'd0;
                      rot_r  <= 3'd4;
                      db_r  <= disp_base;
                      chunk_row <= 14'd0;
                      y_r   <= 10'd0;
                      frow  <= 10'd0;
                      last_row <= 10'd0;
                      init_phase <= 1'b1;
                      side  <= 1'b0;
                      busy  <= 1'b1;
                      st    <= S_FETCH_L;
                  end
              end
              S_FETCH_L: begin
                  rf_start_l <= 1'b1;
                  side <= 1'b0;
                  wait_cnt <= 4'd3;      // let the fetch clear its sticky done
                  st <= S_WAIT_L;
              end
              S_WAIT_L: begin
                  if (wait_cnt != 4'd0) wait_cnt <= wait_cnt - 4'd1;
                  else if (rf_done_l) st <= S_FETCH_R;
              end
              S_FETCH_R: begin
                  rf_start_r <= 1'b1;
                  side <= 1'b1;
                  wait_cnt <= 4'd3;
                  st <= S_WAIT_R;
              end
              S_WAIT_R: begin
                  if (wait_cnt != 4'd0) wait_cnt <= wait_cnt - 4'd1;
                  else if (rf_done_r) begin
                      last_row <= frow;
                      l_addr_r <= l_addr_r + {18'd0, w_r};
                      r_addr_r <= r_addr_r + {18'd0, w_r};
                      slot_r   <= (slot_r == 3'd6) ? 3'd0 : (slot_r + 3'd1);
                      if (init_phase) begin
                          // fill rows 0..min(6,h-1)
                          if ((frow < 10'd6) && (frow + 10'd1 < h_r)) begin
                              frow <= frow + 10'd1;
                              st <= S_FETCH_L;
                          end else begin
                              init_phase <= 1'b0;
                              st <= S_SWEEP;
                          end
                      end else begin
                          st <= S_SWEEP;      // one new row per output row
                      end
                  end
              end
              S_SWEEP: begin
                  // drive columns 0..w+2 through the census windows
                  sweep_c <= sweep_c + 10'd1;
                  if (m_valid) ocnt <= ocnt + 10'd1;
                  if (sweep_c == w_r + 10'd3) begin
                      drain_cnt <= 4'd0;
                      st <= S_DRAIN;
                  end
              end
              S_DRAIN: begin
                  // flush the matcher pipeline; keep counting its
                  // outputs so the tail pulses do not emit duplicates
                  if (m_valid) ocnt <= ocnt + 10'd1;
                  drain_cnt <= drain_cnt + 4'd1;
                  if (drain_cnt == 4'd7) st <= S_NEXT;
              end
              S_NEXT: begin
                  // advance to the next output row (rot = (y-3) mod 7)
                  rot_r <= (rot_r == 3'd6) ? 3'd0 : (rot_r + 3'd1);
                  chunk_row <= chunk_row + ({4'd0, w_r} >> 5);
                  ocnt <= 10'd0;
                  sweep_c <= 10'd0;
                  if (y_r + 10'd1 >= h_r) begin
                      st <= S_WAIT_F3;
                  end else begin
                      y_r <= y_r + 10'd1;
                      // row y+3 is needed next; fetch it if not loaded yet
                      if ((y_r + 10'd4 < h_r) && (y_r + 10'd4 > last_row)) begin
                          frow <= y_r + 10'd4;
                          st <= S_FETCH_L;
                      end else begin
                          st <= S_SWEEP;
                      end
                  end
              end
              S_WAIT_F3: begin
                  // wait for all disparity beats to drain through f3 FIFO and AXI
                  if ((ff_cnt == 6'd0) && !f3_busy) begin
                      busy     <= 1'b0;
                      done_tog <= ~done_tog;
                      st       <= S_IDLE;
                  end
              end
              default: st <= S_IDLE;
            endcase
        end
    end

endmodule
