// Sparse fit: valid observations separated by gaps; no end-of-frame dependency.
module tb_desk_fit_v9;
    parameter integer N=1;
    reg clk=0,rst_n=0,first=0,fire=0;
    reg [9:0] x;
    reg [8:0] y;
    reg [12:0] q,data[0:N*48-1];
    wire fitted,available;
    wire signed [15:0] gx,gy;
    wire signed [23:0] cp8;
    wire [7:0] score;
    wire [5:0] code,inliers;
    integer f=0,t,i;
    desk_fit_v9 dut(.*);
    always #5 clk=~clk;
    initial begin
        $readmemh("samples.hex",data);
        repeat(5)@(negedge clk);
        rst_n=1;
        for(f=-1;f<N;f=f+1)begin
            x=0;y=0;fire=1;first=1;q=0;
            @(negedge clk);
            first=0;
            for(i=0;i<48;i=i+1)begin
                x=96+64*(i%8);y=32+64*(i/8);q=data[(f<0?0:f)*48+i];
                fire=0;
                if((i+f)%3==0)begin
                    @(negedge clk);
                    if(available || fitted)$fatal(1,"stale");
                end
                fire=1;
                @(negedge clk);
                x=32;
                q=1234;
                @(negedge clk);
            end
            fire=0;t=1;
            if(f<0)begin
                repeat(89)@(negedge clk);
                rst_n=0;@(negedge clk);rst_n=1;
            end else begin
                while(!fitted && t<4000)begin @(negedge clk);t=t+1;end
                if(fitted!==1'b1 || t>=4000)$fatal(1,"fit timeout");
                $display("F %0d %0d %0d %0d %0d %0d %0d %0d %0d",f,t,available,code,score,gx,gy,cp8,inliers);
                @(negedge clk);
                if(fitted!==1'b0)$fatal(1,"repeat");
            end
        end
        $display("OK %0d",f);
        $finish;
    end
endmodule
