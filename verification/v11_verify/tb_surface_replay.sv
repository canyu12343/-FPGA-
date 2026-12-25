// Standalone E99 subchains. Feed the original synthetic Q6 and flags only.
// scene_gate_v11 uses bits 7,4,1, which are identical on both sides of
// axial_support_v11. XYZ8 uses the wire flags including axial bit 0.
// Both blocks are clocked here for functional comparison. No CDC claim.
module tb_surface_replay(
    input wire clk, rst,
    input wire in_valid, in_sof, in_eol,
    input wire [23:0] pixel,
    output wire done, safe, error,
    output wire [3:0] present,
    output wire [47:0] xx0, yy0, xx1, yy1,
    output wire [79:0] area,
    output wire [127:0] mx, my, mz,
    output wire [19:0] components,foreground,
    output wire [8:0] strips,
    output wire [31:0] checksum,
    input wire launch, busy,
    input wire [15:0] packet_no,
    input wire [10:0] phase,
    input wire [23:0] payload,
    output wire request,
    output wire [7:0] address,octet
);
    wire v,s,e,hot,broken,invalid,issued;
    wire [15:0] q;
    wire [3:0] objects;
    scene_gate_v11 u_strip(
        .clk(clk),.rst_n(!rst),.in_valid(in_valid),.in_sof(in_sof),
        .in_eol(in_eol),.in_q(pixel[15:0]),.in_conf(pixel[23:16]),
        .out_valid(v),.out_sof(s),.out_eol(e),.out_fg(hot),
        .out_q(q),.protocol_error(broken),.support_rows(strips));
    frontier_locator_v10 #(
        .IMG_W(640),.IMG_H(480),.FX_INT(614),.FY_INT(614),.CX_INT(322),.CY_INT(228),
        .FB_MM_Q4(1186739),.USE_PLANE_SUB(0),.USE_EXTERNAL_FG(1)
    ) u_ccl(
        .clk(clk),.rst_n(!rst),.in_valid(v),.in_sof(s),.in_eol(e),
        .in_disp_q4(q),.in_fg(hot),.cfg_d_min_q4(16'd64),.cfg_d_max_q4(16'd6080),
        .cfg_min_area(16'd16),.cfg_iir_en(1'b0),.cfg_plane_en(1'b0),
        .cfg_plane_a_q16(0),.cfg_plane_b_q16(0),.cfg_plane_c_q16(0),
        .cfg_plane_margin_q4(16'd0),.out_valid(done),
        .out_components(components),.out_stat_crc(checksum),
        .out_obj_valid(objects),.out_obj_x0(xx0),.out_obj_y0(yy0),
        .out_obj_x1(xx1),.out_obj_y1(yy1),.out_obj_area(area),
        .out_obj_x_mm(mx),.out_obj_y_mm(my),.out_obj_z_mm(mz),
        .out_fg_pix_cnt(foreground),.out_frame_error(invalid),.out_result_valid(issued));
    assign error=broken || invalid;
    assign safe=issued && !broken;
    assign present=broken ? 4'd0 : objects;

    // Independent synchronous read port, same latency as contest_mac_v9.
    reg [55:0] data;
    always @(posedge clk) data<=request ? {payload,32'hf00dfeed} : 0;
    xyz8_v12 #(.STEP(22'd1979187),.ORIGIN_X(32'd637298278),
        .ORIGIN_Y(32'd451254682),.F_B(32'd1215220941)) xyz(
        clk,rst,launch,packet_no,busy,phase,data,request,address,octet);
endmodule
