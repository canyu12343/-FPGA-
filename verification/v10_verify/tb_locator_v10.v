// Standalone replay of the same registered plane and CCL interfaces as the
// II=1 stereo top. Expose each error cause before the top-level reduction.
module tb_locator_v10 #(
 parameter W=1280, H=720, FX=1172, FY=1172, CX=640, CY=360, FB=2250240
)(
 input wire clk,rst_n,wr,valid,sof,eol,
 input wire [15:0] q,
 input wire [7:0] conf,
 input wire signed [23:0] a,b,
 input wire signed [31:0] c,
 input wire [15:0] margin, min_area,
 input wire [1:0] mode,
 output wire fg_v,fg_s,fg_e,hit,
 output wire [15:0] out_q,
 output wire done,accepted,found,invalid,
 output wire [3:0] errors,mask,
 output wire [19:0] fg_count,area,
 output wire [11:0] x0,y0,x1,y1,
 output wire signed [31:0] X,Y,Z,
 output wire [8:0] allocated,
 output wire [11:0] joins
);
 wire v,s,e,f;
 wire [15:0] d;
 wire [7:0] z;
 plane_gate_v5 #(.IMG_W(W),.IMG_H(H)) pg(
  .clk(clk),.rst_n(rst_n),.cfg_wr_en(wr),.cfg_plane_en(1'b1),
  .cfg_a_q22({{8{a[23]}},a}),.cfg_b_q22({{8{b[23]}},b}),.cfg_c_q22(c),
  .cfg_margin_q6(margin),.cfg_d_min_q6(16'd192),.cfg_d_max_q6(16'd6144),
  .cfg_epoch_in(16'd1),.in_valid(valid),.in_sof(sof),.in_eol(eol),
  .in_frame_id(32'd1),.in_disp_q6(q),.in_luma(8'd0),.in_conf(conf),
  .out_valid(v),.out_sof(s),.out_eol(e),.out_disp_q6(d),.out_fg_valid(f),.out_conf(z));
`ifdef V10_SUPPORT
 ccl_support_v10 #(.IMG_W(W),.IMG_H(H)) st(
  .clk(clk),.rst_n(rst_n),.mode(mode),.in_valid(v),.in_sof(s),.in_eol(e),
  .in_q(d),.in_conf(z),.in_fg(f),.out_valid(fg_v),.out_sof(fg_s),.out_eol(fg_e),
  .out_q(out_q),.out_fg(hit));
`else
 assign {fg_v,fg_s,fg_e,out_q,hit}={v,s,e,d,f};
`endif
 ccl_3d_locator #(.IMG_W(W),.IMG_H(H),.FX_INT(FX),.FY_INT(FY),.CX_INT(CX),
                   .CY_INT(CY),.FB_MM_Q4(FB),.USE_PLANE_SUB(0),.USE_EXTERNAL_FG(1)) u(
  .clk(clk),.rst_n(rst_n),.in_valid(fg_v),.in_sof(fg_s),.in_eol(fg_e),
  .in_disp_q4(out_q),.in_fg(hit),.cfg_d_min_q4(16'd192),.cfg_d_max_q4(16'd6144),
  .cfg_min_area(min_area),.cfg_iir_en(1'b0),.cfg_plane_en(1'b0),
  .cfg_plane_a_q16(24'd0),.cfg_plane_b_q16(24'd0),.cfg_plane_c_q16(32'd0),
  .cfg_plane_margin_q4(16'd0),.out_valid(done),.out_found(found),
  .out_x0(x0),.out_y0(y0),.out_x1(x1),.out_y1(y1),.out_area(area),
  .out_x_mm(X),.out_y_mm(Y),.out_z_mm(Z),.out_obj_valid(mask),
  .out_err_flags(errors),.out_fg_pix_cnt(fg_count),.out_frame_error(invalid),
  .out_result_valid(accepted));
 assign allocated={1'b0,u.max_alloc_lbl};
 assign joins=u.ef_wr_ptr;
endmodule
