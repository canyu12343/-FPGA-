`timescale 1ns/1ps
module osr3_tx_mac;
    `include "binding.vh"
    reg clk=0,rst=1,start=0;
    always #4 clk=!clk;
    reg [511:0] cert;
    reg [95:0] meta;
    wire busy,done,en,fault;
    wire [7:0] rd,data;
    reg [71:0] sample;
    osr3_mac_v19 #(.CAL_ID(CAL),.SWAP(1),.PREFIX(PFX),
        .STEP(STEP),.ORIGIN_X(OX),.ORIGIN_Y(OY),.F_B(FB)) dut(
        clk,rst,start,cert,meta,busy,done,rd,sample,en,data,fault);
    reg [607:0] tags[0:TESTS-1];
    reg [71:0] mem[0:TESTS*144-1];
    integer row,damage,file,k;
    always @(posedge clk)begin
        if(damage==4 && rd==4)sample<={20'hfffff,52'd0};
        else if((damage==5 && rd==143) || (damage==6 && rd==95))
            sample<={36'd0,20'hc0080,16'd0};
        else sample<=mem[row*144+rd];
    end
    task exercise(input integer index,input integer kind);
        integer t,emitted,errors;
        begin
            row=index;damage=kind;
            {meta,cert}=tags[index];
            case(kind)
                1:meta[63:48]=1067;
                2:meta[47:32]=2;
                3:meta[31:0]=32'h55aa5aa5;
            endcase
            start=1;
            @(negedge clk);
            if(busy!==1 || done!==0 || en!==0)$fatal(1,"grant");
            // All descriptor inputs must be captured on the start edge.
            start=0;meta=0;cert=~cert;
            errors=0;emitted=0;
            for(t=0;t<=1578;t=t+1)begin
                start=kind==7 && t==91;
                @(negedge clk);
                if(done!==(t==1578) || busy!==(t!=1578))$fatal(1,"retire %0d",t);
                if(fault)errors=errors+1;
                if(!kind && en!==(t>=89 && t<1567))$fatal(1,"enable %0d %0d %0d",row,t,fault);
                if(dut.pos>2 && (rd>143 || (index==TESTS-1 && rd>95)))$fatal(1,"slot escape");
                if(en)begin
                    if(errors || (^data===1'bx))$fatal(1,"unknown or resumed byte");
                    if(!kind)$fwrite(file,"%c",data);
                    emitted=emitted+1;
                end
            end
            if(!kind && (emitted!=1478 || errors!=0))$fatal(1,"good packet");
            if(kind && (errors!=1 || emitted>=1478))$fatal(1,"bad packet %0d",kind);
            if(kind>0 && kind<=4 && emitted!=0)$fatal(1,"premature preamble");
        end
    endtask
    initial begin
        row=0;damage=0;
        $readmemh("tags.hex",tags);$readmemh("pairs.hex",mem);
        file=$fopen("mac.bin","wb");
        if(!file)$fatal(1,"mac output");
        repeat(5)@(negedge clk);rst=0;
        for(k=0;k<TESTS;k=k+1)exercise(k,0);
        for(k=1;k<=7;k=k+1)exercise(k==6 ? TESTS-1 : 0,k);
        exercise(TESTS-1,0);exercise(1,0);
        $fclose(file);
        $display("MAC %0d 7 1478 12",TESTS+2);
        $finish;
    end
endmodule
