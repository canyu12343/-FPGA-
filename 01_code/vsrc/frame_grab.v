//=============================================================================
// frame_grab.v -- frame capture: packs the pixel stream into 32 byte beats
//                 for the DDR3 path and keeps a per frame checksum
//-----------------------------------------------------------------------------
//  Pixel clock domain.  Every valid byte from dvp_rx is shifted into a 32
//  byte packing buffer; every 32nd byte is pushed out as
//      one beat {chunk index, 256 bit data} (byte 0 in lane 0, little endian),
//      which an asynchronous FIFO carries to the DDR3 core clock domain.
//
//  End of frame (next VSYNC rising edge): the byte sum of the frame is latched
//  into sh_sum, the byte count into sh_pixels, and frame_tog toggles.  The sum
//  is stable for a whole frame, so a toggle plus a quasi static bus is enough.
//=============================================================================
module frame_grab #(
    parameter integer AW = 19
)(
    input  wire          pclk,
    input  wire          rst,
    // pixel stream (dvp_rx, pixel clock domain)
    input  wire          vsync,
    input  wire          pix_we,
    input  wire [7:0]    pix_data,
    // 32 byte beat stream to the DDR3 path
    output reg           wr_en,
    output reg  [271:0]  wr_data,      // {buf_sel, chunk index[14:0], data[255:0]}
    input  wire          wr_full,
    // frame results (stable until the next frame_tog)
    output reg  [31:0]   sh_sum,
    output reg  [AW-1:0] sh_pixels,
    output reg           frame_tog
);
    reg        vs_d;
    reg        active;
    reg [31:0] sum;
    reg [AW-1:0] cnt;

    reg [255:0] pk_buf;
    reg [4:0]   pk_cnt;
    reg [14:0]  pk_idx;
    reg         buf_sel;      // ping pong: toggles at every frame start
    reg [15:0]  frame_no;

    always @(posedge pclk) begin
        if (rst) begin
            vs_d      <= 1'b1;
            active    <= 1'b0;
            sum       <= 32'd0;
            cnt       <= {AW{1'b0}};
            sh_sum    <= 32'd0;
            sh_pixels <= {AW{1'b0}};
            frame_tog <= 1'b0;
            wr_en     <= 1'b0;
            wr_data   <= 272'd0;
            pk_buf    <= 256'd0;
            pk_cnt    <= 5'd0;
            pk_idx    <= 15'd0;
            buf_sel   <= 1'b0;
            frame_no  <= 16'd0;
        end else begin
            vs_d <= vsync;
            wr_en<= 1'b0;

            if (vsync && !vs_d) begin
                // frame boundary: close the previous frame, start a new one
                if (active) begin
                    sh_sum    <= sum;
                    sh_pixels <= cnt;
                    frame_tog <= ~frame_tog;
                end
                sum    <= 32'd0;
                cnt    <= {AW{1'b0}};
                active <= 1'b1;
                pk_cnt <= 5'd0;
                pk_idx <= 15'd0;
                pk_buf <= 256'd0;
                /* the buffer that was being written is now complete; the next
                 * frame goes to the other one */
                buf_sel  <= frame_no[0];
                frame_no <= frame_no + 16'd1;
            end else if (pix_we && active) begin
                cnt   <= cnt + {{(AW-1){1'b0}}, 1'b1};
                sum   <= sum + {24'd0, pix_data};

                // 32 byte packing (byte 0 ends up in lane 0)
                pk_buf <= {pix_data, pk_buf[255:8]};
                if (pk_cnt == 5'd31) begin
                    pk_cnt <= 5'd0;
                    if (!wr_full) begin
                        wr_en   <= 1'b1;
                        wr_data <= {buf_sel, pk_idx, pix_data, pk_buf[255:8]};
                        pk_idx  <= pk_idx + 15'd1;
                    end
                end else begin
                    pk_cnt <= pk_cnt + 5'd1;
                end
            end
        end
    end

endmodule
