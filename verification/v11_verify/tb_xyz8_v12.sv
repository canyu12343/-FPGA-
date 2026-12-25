// Exercise every ordinary packet including starts without a reset.
module tb_xyz8_v12;
    reg clk=0,rst=1,start=0,busy=0;
    reg [15:0] blk;
    reg [10:0] pos;
    reg [55:0] sample;
    wire request;
    wire [7:0] address,octet;
    reg [23:0] mem[0:307199];
    reg [31:0] c[0:3];
    integer k, j, fd, n, probes;
    always #4 clk=~clk;
    xyz8_v12 #(.STEP(`STEP),.ORIGIN_X(`XC),.ORIGIN_Y(`YC),.F_B(`FB)) dut(
        clk,rst,start,blk,busy,pos,sample,request,address,octet);
    always @(posedge clk) sample<=request ? {mem[blk*192+address],32'habadcafe} : 56'bx;
    initial begin
        $readmemh("input.hex",mem);
        fd=$fopen("observed.bin","wb");
        if(fd==0)$fatal(1,"open");
        repeat(5) @(negedge clk);
        rst=0;
        for(k=0;k<1599;k=k+1)begin
            start=1;busy=0;blk=k;pos=0;
            @(negedge clk);
            start=0;busy=1;probes=0;
            for(j=0;j<146;j=j+1)begin
                pos=j;
                #1;
                if(request!==((j>=8)&&(j<40)))$fatal(1,"port");
                if(request)begin
                    if(address>=192 || ^address===1'bx)$fatal(1,"range");
                    probes=probes+1;
                end
                if(j>=82)begin
                    if(^octet===1'bx)$fatal(1,"undefined");
                    $fwrite(fd,"%c",octet);
                end
                @(negedge clk);
            end
            if(probes!=32)$fatal(1,"read count");
        end
        $fclose(fd);
        $display("ALL_ORDINARY_BLOCKS");
        $finish;
    end
endmodule
