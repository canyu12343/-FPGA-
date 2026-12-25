// Pixel-by-pixel differential test. The reference is unmodified.
// Each result is independently checked in Python (areas, bounds, coordinates).
`timescale 1ns/1ps
module tb_center_ccl_v9;
    parameter integer W=96,H=32,NF=4,FX_INT=512,FY_INT=512,CX_INT=48,CY_INT=16,FB_MM_Q4=1048576;
    reg clk=0, rst_n=0, in_valid=0, in_sof=0, in_eol=0, in_fg=0, iir=0;
    reg [15:0] q, min_area;
    reg [31:0] meta;
    reg [31:0] ram[0:(W*H+1)*NF-1];
    always #5 clk=!clk;
    integer f=-1,i,j,tick=0,last=0,k;
    reg [1:0] got=0;
    wire [1:0] done;
    always @(posedge clk)tick<=tick+1;
    for(genvar g=0;g<2;g=g+1) begin: lane
        wire invalid,found,valid,result;
        wire [3:0] flags,mask;
        wire [19:0] count,area;
        wire [11:0] x0,x1,y0,y1;
        wire [47:0] xlo,ylo,xhi,yhi;
        wire [79:0] sizes;
        wire signed [31:0] x,y,z;
        wire [127:0] X,Y,Z;
        `define CONNECT #(.IMG_W(W),.IMG_H(H),.FX_INT(FX_INT),.FY_INT(FY_INT),.CX_INT(CX_INT),.CY_INT(CY_INT), \
          .FB_MM_Q4(FB_MM_Q4),.USE_EXTERNAL_FG(1)) dut(.clk(clk),.rst_n(rst_n),.in_valid(in_valid), \
          .in_sof(in_sof),.in_eol(in_eol),.in_disp_q4(q),.in_fg(in_fg),.cfg_min_area(min_area), \
          .cfg_iir_en(iir),.cfg_plane_en(1'b0),.cfg_plane_a_q16(24'd0),.cfg_plane_b_q16(24'd0), \
          .cfg_plane_c_q16(32'd0),.cfg_plane_margin_q4(16'd0),.cfg_d_min_q4(16'd1),.cfg_d_max_q4(16'd65534), \
          .out_valid(valid),.out_ccl_done(done[g]),.out_result_valid(result),.out_found(found), \
          .out_obj_valid(mask),.out_err_flags(flags),.out_frame_invalid(invalid),.out_fg_pix_cnt(count), \
          .out_x0(x0),.out_x1(x1),.out_y0(y0),.out_y1(y1),.out_area(area),.out_x_mm(x),.out_y_mm(y), \
          .out_z_mm(z),.out_obj_x0(xlo),.out_obj_x1(xhi),.out_obj_y0(ylo),.out_obj_y1(yhi), \
          .out_obj_area(sizes),.out_obj_x_mm(X),.out_obj_y_mm(Y),.out_obj_z_mm(Z));
        if(g==0)begin: orig
            ccl_3d_locator `CONNECT
        end else begin: variant
            exact_ccl `CONNECT
        end
        `undef CONNECT
        integer h;
        always @(negedge clk) if(rst_n && done[g]===1'b1) begin
            if(got[g] || f<0 || f>=NF || in_valid || !last)$fatal(1,"pulse %d %d",f,g);
            got[g]=1'b1;
            if(valid!==1'b1 || result!==!invalid || found!==mask[0] || invalid!==(flags!=0))$fatal(1,"status");
            if(!found && ({x0,x1,y0,y1,area,x,y,z,mask}!==0))$fatal(1,"invalid leak");
            if(found && ({x0,x1,y0,y1,area,x,y,z}!=={xlo[11:0],xhi[11:0],ylo[11:0],yhi[11:0],sizes[19:0],X[31:0],Y[31:0],Z[31:0]}))$fatal(1,"TOP1 differs");
            $display("F %0d %0d %0d %0d %0d %0d %0d",f,g,tick-last,invalid,flags,mask,count);
            for(h=0;h<4;h=h+1)if(mask[h])
                $display("R %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d",f,g,h,
                    sizes[h*20+:20],xlo[h*12+:12],ylo[h*12+:12],xhi[h*12+:12],yhi[h*12+:12],
                    $signed(X[h*32+:32]),$signed(Y[h*32+:32]),$signed(Z[h*32+:32]));
        end
    end
    initial begin
        $readmemh("pixels.txt",ram);
        repeat(6)@(negedge clk);
        rst_n=1; j=0;
        for(f=0;f<NF;f=f+1)begin
            @(negedge clk);#1;
            got=0;last=0;
            meta=ram[j];j=j+1;
            {iir,min_area}=meta[16:0];
            for(i=0;i<W*H;i=i+1) begin
                repeat(ram[j][19:17])begin
                    in_valid=0;in_sof=0;in_eol=0;q=16'hxxxx;in_fg=1'bx;
                    @(negedge clk);#1;
                end
                in_valid=1;in_sof=(i==0);in_eol=(i%W==W-1);{in_fg,q}=ram[j][16:0];
                j=j+1;
                @(negedge clk);#1;
            end
            in_valid=0;in_sof=0;in_eol=0;last=tick;
            while(got!==2'b11 && tick-last<100000)begin @(negedge clk);#1;end
            if(got!==2'b11)$fatal(1,"deadlock %0d %b",f,got);
            repeat(3)@(negedge clk);
        end
        $display("H %0d %0d %0d %0d %0d",lane[1].variant.dut.hit0,lane[1].variant.dut.hit1,
            lane[1].variant.dut.hit2,lane[1].variant.dut.hit3,lane[1].variant.dut.hit4);
        $display("OK %0d",f);
        $finish;
    end
endmodule
