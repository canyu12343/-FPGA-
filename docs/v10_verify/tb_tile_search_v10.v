module tb_tile_search_v10 #(parameter W=1280,H=720)(
 input wire clk,rst_n,wr,in_v,in_s,in_e,
 input wire [15:0] q,
 input wire [7:0] luma,conf,
 input wire [31:0] frame_id,
 input wire [15:0] epoch,
 input wire signed [23:0] a,b,
 input wire signed [31:0] c,
 input wire ok,
 input wire [15:0] minimum,floor_q,margin,
 input wire [7:0] middle,width,
 output wire [31:0] tag_id,pg_id,
 output wire [15:0] tag_epoch,
 output wire pg_v,pg_s,pg_e,
 output wire [15:0] pg_q,
 output wire done,
 output wire [4:0] errors,
 output wire [3:0] hints,
 output wire [47:0] x0,y0,x1,y1,
 output wire [79:0] area,
 output wire [19:0] count,
 output wire tile_v,tile_s,tile_e,hit,
 output wire [15:0] mean
);
 wire [15:0] pe;
 wire signed [15:0] res;
 wire [7:0] pc,pl;
 plane_gate_v5 #(.IMG_W(W),.IMG_H(H)) pg(
    .clk(clk),.rst_n(rst_n),.cfg_wr_en(wr),.cfg_plane_en(1'b1),
    .cfg_a_q22({{8{a[23]}},a}),.cfg_b_q22({{8{b[23]}},b}),.cfg_c_q22(c),
    .cfg_margin_q6(margin),.cfg_d_min_q6(minimum),.cfg_d_max_q6(16'd6144),
    .cfg_epoch_in(epoch),.in_valid(in_v),.in_sof(in_s),.in_eol(in_e),
    .in_frame_id(frame_id),.in_disp_q6(q),.in_luma(luma),.in_conf(conf),
    .out_valid(pg_v),.out_sof(pg_s),.out_eol(pg_e),.out_frame_id(pg_id),.out_cfg_epoch(pe),
    .out_disp_q6(pg_q),.out_luma(pl),.out_res_q6(res),.out_conf(pc));
 tile_search_v10 #(.IMG_W(W),.IMG_H(H)) dut(
    clk,rst_n,pg_v,pg_s,pg_e,pg_q,res,pc,pl,ok,minimum,floor_q,margin,middle,width,
    pg_id,pe,tag_id,tag_epoch,done,errors,hints,x0,y0,x1,y1,area,count,tile_v,tile_s,tile_e,hit,mean);
endmodule
