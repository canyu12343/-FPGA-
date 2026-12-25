// 8x8 hypothesis stream for the host verifier. No metric valid or alarm
// output is generated. Do not connect a hint to an official measurement.
// Configuration and the corresponding plane must be frozen at the same SOF.
// Upstream guarantees ordered pixels; reset immediately on a cancelled frame.
module tile_search_v10 #(
    parameter IMG_W=1280,
    parameter IMG_H=720
)(
    input wire clk,rst_n,
    input wire in_valid,in_sof,in_eol,
    input wire [15:0] in_q,
    input wire signed [15:0] in_res,
    input wire [7:0] in_conf,in_luma,
    input wire cfg_ok,
    input wire [15:0] cfg_min_q6,cfg_floor_q6,cfg_margin_q6,
    input wire [7:0] cfg_middle,cfg_width,
    input wire [31:0] frame_id,
    input wire [15:0] cfg_epoch,
    output reg [31:0] hint_frame,
    output reg [15:0] hint_epoch,
    output wire done,
    output wire [4:0] errors,
    output wire [3:0] hint_valid,
    output wire [47:0] x0,y0,x1,y1,
    output wire [79:0] area_tiles,
    output wire [19:0] fg_tiles,
    output wire tile_valid,tile_sof,tile_eol,tile_hit,
    output wire [15:0] tile_q
);
    wire v,s,e,bad;
    wire [8:0] x,y;
    wire [6:0] count;
    wire [18:0] total;
    wire signed [8:0] score;
    wire signed [14:0] delta;
    wire [7:0] width;
    always @(posedge clk) begin
        if(!rst_n) begin hint_frame<=0; hint_epoch<=0; end
        else if(in_valid && in_sof) begin hint_frame<=frame_id; hint_epoch<=cfg_epoch; end
    end
    tile_votes_v10 #(.IMG_W(IMG_W),.IMG_H(IMG_H)) votes(
        clk,rst_n,in_valid,in_sof,in_eol,in_q,in_res,in_conf,in_luma,
        cfg_ok,cfg_min_q6,cfg_floor_q6,cfg_margin_q6,cfg_middle,cfg_width,
        bad,v,s,e,x,y,count,total,score,delta,width);
    tile_regions_v10 #(.IMG_W(IMG_W)) regions(
        clk,rst_n,v,s,e,x,y,count,total,score,delta,width,tile_valid,tile_sof,tile_eol,tile_hit,tile_q);
    wire [3:0] valid,flags;
    wire [47:0] a,b,c,d;
    wire [79:0] raw_area;
    wire result;
    ccl_3d_locator #(.IMG_W(IMG_W/8),.IMG_H(IMG_H/8),
        .USE_PLANE_SUB(0),.USE_EXTERNAL_FG(1)) ccl(
        .clk(clk),.rst_n(rst_n),.in_valid(tile_valid),.in_sof(tile_sof),.in_eol(tile_eol),
        .in_disp_q4(tile_q),.in_fg(tile_hit),.cfg_d_min_q4(16'd1),.cfg_d_max_q4(16'd6143),
        .cfg_min_area(16'd4),.cfg_iir_en(1'b0),.cfg_plane_en(1'b0),
        .cfg_plane_a_q16(24'd0),.cfg_plane_b_q16(24'd0),.cfg_plane_c_q16(32'd0),
        .cfg_plane_margin_q4(16'd0),.out_valid(done),.out_result_valid(result),
        .out_obj_valid(valid),.out_obj_x0(a),.out_obj_y0(b),.out_obj_x1(c),.out_obj_y1(d),
        .out_obj_area(raw_area),.out_fg_pix_cnt(fg_tiles),.out_err_flags(flags));
    assign errors={bad,flags};
    assign hint_valid=(result && !bad) ? valid : 4'b0;
    genvar i;
    generate for(i=0;i<4;i=i+1) begin: roi
        // The centre of the 3x3 tile neighbourhood arrives one tile late on
        // both axes. The first two columns/rows are always outside the ROI.
        assign x0[i*12+:12]=hint_valid[i] ? {a[i*12+:9]-9'd1,3'd0} : 12'd0;
        assign y0[i*12+:12]=hint_valid[i] ? {b[i*12+:9]-9'd1,3'd0} : 12'd0;
        assign x1[i*12+:12]=hint_valid[i] ? {c[i*12+:9]-9'd1,3'd7} : 12'd0;
        assign y1[i*12+:12]=hint_valid[i] ? {d[i*12+:9]-9'd1,3'd7} : 12'd0;
        assign area_tiles[i*20+:20]=hint_valid[i] ? raw_area[i*20+:20] : 20'd0;
    end endgenerate
endmodule
