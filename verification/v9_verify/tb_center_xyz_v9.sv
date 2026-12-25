`timescale 1ns/1ps
module tb_center_xyz_v9;
    parameter integer N=1;
    parameter [19:0] CX=0,CY=0;
    parameter [23:0] GX=0,GY=0;
    parameter [31:0] GZ=0;
    reg clk=0,rst_n=0,start=0;
    always #5 clk=~clk;
    wire ready,valid,error;
    reg [19:0] area;
    reg [31:0] sx,sy;
    reg [33:0] sd;
    wire signed [31:0] ox,oy,oz;
    reg [214:0] vectors[0:N-1];
    reg expected_error;
    reg signed [31:0] ex,ey,ez;
    integer i,j,nclock,maximum=0,errors=0;
    center_xyz_v9 #(.CX_256(CX),.CY_256(CY),.GAIN_X4096(GX),
        .GAIN_Y4096(GY),.GAIN_Z256(GZ)) dut(
        clk,rst_n,start,ready,area,sx,sy,sd,valid,error,ox,oy,oz);
    initial begin
        $readmemh("vectors.hex",vectors);
        repeat(3) @(negedge clk);
        rst_n=1;
        @(negedge clk);
        // Cancel an in-flight computation in every phase including the last clock.
        for (j=0;j<209;j=j+13) begin
            {area,sx,sy,sd,expected_error,ex,ey,ez}=vectors[0];
            if (!ready || valid || expected_error) $fatal(1,"idle before reset");
            start=1;
            @(negedge clk);start=0;
            repeat(j) @(negedge clk);
            if (valid || ready) $fatal(1,"unexpected completion");
            rst_n=0;
            @(negedge clk);
            if (valid || error || ready) $fatal(1,"reset");
            rst_n=1;
            @(negedge clk);
        end
        for (i=0;i<N;i=i+1) begin
            if (!ready) $fatal(1,"not ready");
            {area,sx,sy,sd,expected_error,ex,ey,ez}=vectors[i];
            start=1;
            @(negedge clk);nclock=0;
            area=0;sx=32'hffffffff;sy=0;sd=0;
            while (!valid && nclock<224) begin
                if (ready) $fatal(1,"missed reply %0d",i);
                start=(nclock==12 || nclock==151);
                @(negedge clk);nclock=nclock+1;
            end
            start=0;
            if (nclock>maximum) maximum=nclock;
            if (expected_error) errors=errors+1;
            if (valid!==1'b1 || ready!==1'b1 || error!==expected_error || ox!==ex || oy!==ey || oz!==ez ||
                (!expected_error && nclock!=209))
                $fatal(1,"record %0d latency %0d err %b/%b got %d %d %d wanted %d %d %d",
                       i,nclock,error,expected_error,ox,oy,oz,ex,ey,ez);
        end
        repeat(6) begin
            @(negedge clk);
            if (valid || !ready || error) $fatal(1,"trailing record");
        end
        $display("PASS XYZ records=%0d errors=%0d max=%0d resets=17",N,errors,maximum);
        $finish;
    end
endmodule

