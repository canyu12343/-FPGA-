// Optional same-frame foreground for the 640x480, D96, rectified Q6 branch.
// A filtered component's bounds are an ROI. Its XYZ uses only measured samples.
// Parameter FB_MM_Q4 is a legacy ABI name. It must hold round(fx * B * 64).
module desk_locator_v9 #(
    parameter integer FX_INT=586,FY_INT=586,CX_INT=320,CY_INT=240,
    parameter integer FB_MM_Q4=1140122,VOTES=13
)(
    input wire clk,input wire rst_n,input wire in_valid,in_sof,in_eol,
    input wire [15:0] in_q,input wire [7:0] in_conf,
    output reg out_valid,output wire out_found,
    output wire [11:0] out_x0,out_y0,out_x1,out_y1,
    output wire [19:0] out_area,
    output wire signed [31:0] out_x_mm,out_y_mm,out_z_mm,
    output reg [3:0] out_obj_valid,
    output reg [47:0] out_obj_x0,out_obj_y0,out_obj_x1,out_obj_y1,
    output reg [79:0] out_obj_area,
    output reg [127:0] out_obj_x_mm,out_obj_y_mm,out_obj_z_mm,
    output wire out_lbl_overflow,output reg out_frame_invalid,output reg [3:0] out_err_flags,
    output reg [19:0] out_fg_pix_cnt,
    output wire out_ccl_done,out_frame_error,out_result_valid,
    output wire sample_valid,sample_sof,sample_eol,sample_last,sample_fg,
    output wire [15:0] sample_q,output wire [3:0] sample_error,
    output wire plane_ok,output wire [5:0] plane_code,output wire [7:0] plane_score
);
    wire active;
    desk_stream_v9 #(.VOTES(VOTES)) desk(
        .clk(clk),.rst_n(rst_n),.in_valid(in_valid),.in_sof(in_sof),.in_eol(in_eol),
        .in_q(in_q),.in_conf(in_conf),.out_valid(sample_valid),.out_sof(sample_sof),
        .out_eol(sample_eol),.out_last(sample_last),.out_fg(sample_fg),.out_q(sample_q),
        .busy(active),.plane_ok(plane_ok),.error(sample_error),.plane_code(plane_code),.plane_score(plane_score));

    wire done;
    wire [3:0] flags,valid;
    wire [47:0] x0,y0,x1,y1;
    wire [79:0] area;
    wire [127:0] xm,ym,zm;
    wire [19:0] points;
    desk_ccl_v9 #(
        .IMG_W(320),.IMG_H(240),.FX_INT(FX_INT),.FY_INT(FY_INT),.CX_INT(CX_INT),.CY_INT(CY_INT),
        .FB_MM_Q4(FB_MM_Q4),.USE_PLANE_SUB(0),.USE_EXTERNAL_FG(1)
    ) labels(
        .clk(clk),.rst_n(rst_n),.in_valid(sample_valid),.in_sof(sample_sof),.in_eol(sample_eol),
        .in_disp_q4(sample_q),.in_fg(sample_fg),
        .cfg_d_min_q4(16'd1),.cfg_d_max_q4(16'd6080),.cfg_min_area(16'd48),.cfg_iir_en(1'b0),
        .cfg_plane_en(1'b0),.cfg_plane_a_q16(24'd0),.cfg_plane_b_q16(24'd0),.cfg_plane_c_q16(32'd0),
        .cfg_plane_margin_q4(16'd0),.out_valid(done),.out_obj_valid(valid),
        .out_obj_x0(x0),.out_obj_y0(y0),.out_obj_x1(x1),.out_obj_y1(y1),
        .out_obj_area(area),.out_obj_x_mm(xm),.out_obj_y_mm(ym),.out_obj_z_mm(zm),
        .out_err_flags(flags),.out_fg_pix_cnt(points));
    wire [3:0] usable;
    genvar h;
    generate for(h=0;h<4;h=h+1)begin: qualify
        wire [11:0] x=x0[12*h+:12],y=y0[12*h+:12],X=x1[12*h+:12],Y=y1[12*h+:12];
        wire [11:0] w=X+1'b1-x,b=Y+1'b1-y;
        wire [23:0] extent=w*b;
        wire [19:0] n=area[20*h+:20];
        assign usable[h]=valid[h] && n>=48 && n<38400 && w>=4 && b>=4 &&
                         x>=1 && y>=1 && X<319 && Y<239 && {1'b0,n,3'b0}>=extent;
    end endgenerate

    // Ready/valid and data originate in the same registered CCL result.
    // Compact in stable area order. No mixing with previously accepted slots.
    wire failure=|flags || |sample_error || !plane_ok;
    reg [163:0] slots[0:3];
    reg [3:0] present;
    integer j,nout;
    always @(*)begin
        present=0;nout=0;
        for(j=0;j<4;j=j+1)slots[j]=0;
        for(j=0;j<4;j=j+1)begin
            if(usable[j] && !failure)begin
                present[nout]=1;
                slots[nout]={x0[j*12+:11],1'b0,y0[j*12+:11],1'b0,
                             x1[j*12+:11],1'b1,y1[j*12+:11],1'b1,
                             area[j*20+:20],xm[j*32+:32],ym[j*32+:32],zm[j*32+:32]};
                nout=nout+1;
            end
        end
    end
    integer i;
    always @(posedge clk)begin
        if(!rst_n)begin
            out_valid<=0;out_obj_valid<=0;out_err_flags<=0;out_frame_invalid<=0;out_fg_pix_cnt<=0;
            out_obj_x0<=0;out_obj_y0<=0;out_obj_x1<=0;out_obj_y1<=0;
            out_obj_area<=0;out_obj_x_mm<=0;out_obj_y_mm<=0;out_obj_z_mm<=0;
        end else begin
            out_valid<=done;
            if(done)begin
                out_obj_valid<=present;
                out_frame_invalid<=failure;
                out_err_flags<=flags | (((|sample_error)||!plane_ok)?4'd8:4'd0);
                out_fg_pix_cnt<=points;
                for(i=0;i<4;i=i+1)begin
                    {out_obj_x0[12*i+:12],out_obj_y0[12*i+:12],
                     out_obj_x1[12*i+:12],out_obj_y1[12*i+:12],
                     out_obj_area[20*i+:20],out_obj_x_mm[32*i+:32],
                     out_obj_y_mm[32*i+:32],out_obj_z_mm[32*i+:32]}<=slots[i];
                end
            end
        end
    end
    assign out_lbl_overflow=out_err_flags[0];
    assign out_ccl_done=out_valid;
    assign out_frame_error=out_frame_invalid;
    assign out_result_valid=out_valid && !out_frame_invalid;
    assign out_found=out_obj_valid[0];
    assign out_x0=out_obj_x0[11:0];assign out_y0=out_obj_y0[11:0];
    assign out_x1=out_obj_x1[11:0];assign out_y1=out_obj_y1[11:0];
    assign out_area=out_obj_area[19:0];
    assign out_x_mm=out_obj_x_mm[31:0];assign out_y_mm=out_obj_y_mm[31:0];assign out_z_mm=out_obj_z_mm[31:0];
endmodule
