// Qualify every raw RGB565 line, including the first three rows of each
// 4x4 average. The underlying store only counted emitted downsampled rows.
// Hold cap_err_flag stable a PCLK before exporting the completion toggle.
module dvp_checked_v9 #(
    parameter integer OUT_W=160,OUT_H=120,DOWN_FACTOR=4
)(
    input wire pclk,rst_async,vsync,href,
    input wire [7:0] din,
    input wire cap_req_tog,
    output reg cap_done_tog,cap_err_flag,
    output wire vsync_tog,output wire [15:0] frame_cnt,
    input wire rd_clk,input wire [14:0] rd_addr,output wire [7:0] rd_dout
);
    localparam integer BYTES=OUT_W*DOWN_FACTOR*2,ROWS=OUT_H*DOWN_FACTOR;
    wire done,store_error;
    dvp_down4_fb_v61 #(.OUT_W(OUT_W),.OUT_H(OUT_H),.DOWN_FACTOR(DOWN_FACTOR)) fb(
        .pclk(pclk),.rst_async(rst_async),.vsync(vsync),.href(href),.din(din),
        .cap_req_tog(cap_req_tog),.cap_done_tog(done),.cap_err_flag(store_error),
        .vsync_tog(vsync_tog),.frame_cnt(frame_cnt),
        .rd_clk(rd_clk),.rd_addr(rd_addr),.rd_dout(rd_dout));
    reg [1:0] sr;
    always @(posedge pclk or posedge rst_async)
        if(rst_async)sr<=3;else sr<={sr[0],1'b0};
    reg prev_vs,prev_href,bad,closed_bad,seen;
    reg [11:0] nbyte;
    reg [10:0] nrow;
    always @(posedge pclk)begin
        if(sr[1])begin
            prev_vs<=1;prev_href<=0;bad<=0;closed_bad<=1;
            nbyte<=0;nrow<=0;seen<=0;cap_done_tog<=0;cap_err_flag<=0;
        end else begin
            prev_vs<=vsync;prev_href<=href;
            if(vsync && !prev_vs)begin
                closed_bad<=bad || href || prev_href || nrow!=ROWS;
                nbyte<=0;nrow<=0;bad<=href;
            end else if(href)begin
                if(vsync || nrow>=ROWS || nbyte>=BYTES)bad<=1;
                if(nbyte<BYTES)nbyte<=nbyte+1'b1;
            end else if(prev_href)begin
                if(nbyte!=BYTES || nrow>=ROWS)bad<=1;
                nbyte<=0;
                if(nrow<ROWS)nrow<=nrow+1'b1;
            end
            if(done!=seen)cap_err_flag<=closed_bad || store_error;
            seen<=done;
            cap_done_tog<=seen;
        end
    end
endmodule
