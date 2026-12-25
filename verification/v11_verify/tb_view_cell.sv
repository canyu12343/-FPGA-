module tb_view_cell;
    localparam W=640,N=480*W;
    reg clk=0;
    reg [31:0] stimulus[0:N-1];
    reg [8:0] expected[0:N/4-1];
    reg [9:0] x;
    reg [8:0] y;
    reg [31:0] v;
    reg go;
    wire [8:0] answer;
    integer i,which,j,stalls=0;
    view_cell_v11 dut(clk,go,x,y,v[31:24],v[23:16],v[15:0],answer);
    task step;
        begin #1;clk=1;#1;clk=0;end
    endtask
    initial begin
        for(which=0;which<3;which=which+1)begin
            $readmemh($sformatf("raw%0d.hex",which),stimulus);
            $readmemh($sformatf("ref%0d.hex",which),expected);
            j=0;
            for(i=0;i<N;i=i+1)begin
                if((i+which*7)%13==0)begin
                    go=0;x=10'bx;y=9'bx;v=32'bx;step();stalls=stalls+1;
                end
                go=1;x=i%W;y=i/W;v=stimulus[i];
                #1;
                if(x[0] && y[0])begin
                    if(expected[j]!==answer || ^answer===1'bx)
                        $fatal(1,"which=%0d row=%0d col=%0d expected=%0h got=%0h",which,y,x,expected[j],answer);
                    j=j+1;
                end
                step();
            end
            if(j!=76800)$fatal(1,"tile count");
        end
        $display("PASS 3x307200 pixels 230400 cells %0d stalls",stalls);
        $finish;
    end
endmodule
