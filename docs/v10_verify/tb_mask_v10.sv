// Accept only a binary occupancy raster through stdin. No image, line, or
// disparity files. The constant foreground code exercises label topology.
module tb_mask_v10;
    reg clk=0,rst_n=0,v=0,sof=0,eol=0;
    reg [15:0] code=16'hffff;
    wire out_v,fail,usable;
    wire [3:0] flags;
    wire [19:0] n;
    ccl_3d_locator #(.IMG_W(640),.IMG_H(480),.FX_INT(586),.FY_INT(586),
        .CX_INT(320),.CY_INT(240),.FB_MM_Q4(1140122),
        .USE_PLANE_SUB(0),.USE_EXTERNAL_FG(0)) d(
        .clk(clk),.rst_n(rst_n),.in_valid(v),.in_sof(sof),.in_eol(eol),
        .in_disp_q4(code),.in_fg(1'b0),.cfg_d_min_q4(16'd64),.cfg_d_max_q4(16'd6080),
        .cfg_min_area(16'd16),.cfg_iir_en(1'b0),.cfg_plane_en(1'b0),
        .cfg_plane_a_q16(24'sd0),.cfg_plane_b_q16(24'sd0),.cfg_plane_c_q16(32'sd0),
        .cfg_plane_margin_q4(16'd0),.out_valid(out_v),.out_err_flags(flags),
        .out_fg_pix_cnt(n),.out_frame_error(fail),.out_result_valid(usable));
    always #1 clk=~clk;
    reg [639:0] mask;
    integer i,j,k,ok,seen,lat;
    initial begin
        for(i=0;i<8;i=i+1)begin
            rst_n=0;repeat(4)@(negedge clk);rst_n=1;seen=0;
            for(j=0;j<480;j=j+1)begin
                ok=$fscanf(32'h80000000,"%h",mask);
                if(ok!=1 || (^mask===1'bx))$fatal(1,"missing occupancy line");
                for(k=0;k<640;k=k+1)begin
                    v=1;sof=j==0 && k==0;eol=k==639;
                    code=mask[k] ? 16'd128:16'hffff;
                    if(mask[k])seen=seen+1;
                    @(negedge clk);
                end
                v=0;sof=0;eol=0;
                if(j!=479)repeat(7)@(negedge clk);
            end
            lat=0;
            while(out_v!==1 && lat<300000)begin lat=lat+1;@(negedge clk);end
            if(out_v!==1 || n!==seen || usable!==!fail || fail!==(flags!=0) || (^flags===1'bx))
                $fatal(1,"invalid output %0d %0d %0d %0d %0d %0d %0d",i,n,seen,flags,usable,fail,out_v);
            $display("MASK %0d %0d %0d %0d %0d %0d",i,n,flags,usable,d.max_alloc_lbl,lat);
        end
        $display("PASS occupancy");$finish;
    end
endmodule
