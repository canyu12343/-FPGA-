// Exercise registered reads, full-speed successive grants and the last certificate.
`timescale 1ns/1ps
module tb_osr2 #(parameter integer BLOCKS=1280);
    reg clk=0,rst=1,start=0;
    always #4 clk=~clk;
    reg [95:0] meta=0;
    reg [511:0] cert=0;
    reg [55:0] memory[0:BLOCKS*240-1];
    reg [55:0] sample;
    wire busy,done,en;
    wire [7:0] address,data;
    reg [15:0] indices[0:BLOCKS-1];
    integer k,j,fd,count,bytes,cycles,prev;
    contest_mac_v9 #(.CAL_ID(32'h81a34f92),.EPOCH(99),.CALIBRATED(1),.SWAP(1)) dut(
        clk,rst,start,cert,meta,busy,done,address,sample,en,data);
    always @(posedge clk) sample<=memory[k*240+address];
    always @(negedge clk) begin
        cycles=cycles+1;
        if (cycles>BLOCKS*1400+50) $fatal(1,"timeout");
        if (en) begin
            if ((^data)===1'bx) $fatal(1,"unknown octet");
            if (bytes==0 && cycles-prev<13) $fatal(1,"short IFG");
            if (bytes>0 && cycles-prev!=1) $fatal(1,"hole");
            prev=cycles;
            $fwrite(fd,"%c",data);
            bytes=bytes+1;
        end
        if (done) begin
            if (bytes!=1366 || en || busy) $fatal(1,"wire length or end error");
            count=count+1; bytes=0;
        end
    end
    initial begin
        $readmemh("pixels.hex",memory);
        $readmemh("blocks.hex",indices);
        bytes=0; count=0; cycles=0; prev=-100;
        fd=$fopen("wire.bin","wb");
        if (!fd) $fatal(1,"file");
        k=0;
        repeat(4) @(negedge clk);
        #1 rst=0;
        for(k=0;k<BLOCKS;k=k+1) begin
            meta={32'h395ba240+k,indices[k],16'hffff,
                  (indices[k]==1279 ? 32'h76b4d18c:32'd0)};
            for(j=0;j<64;j=j+1) cert[511-8*j-:8]=(j*11+k*7)&255;
            start=1;
            @(negedge clk);
            #1 start=0;
            // Perturb the header pins. Grant must already have captured all fields.
            cert=~cert;
            meta=~meta;
            wait(done===1'b1);
            @(negedge clk); #1;
        end
        $fclose(fd);
        if (count!=BLOCKS || bytes!=0) $fatal(1,"missing frame");
        $display("PASS OSR2 bytes, grants, IFG and synchronous port");
        $finish;
    end
endmodule
