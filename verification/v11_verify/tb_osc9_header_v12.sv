// Independent equivalence of the cycle interface. Test project is local,
// with generated unicast fields. No real images, NIC traffic or camera data.
module tb_osc9_header_v12;
    reg clk=0, rst=1, start=0;
    reg [95:0] meta=0;
    reg [511:0] cert=0;
    wire [7:0] old_rd,new_rd,old_data,new_data;
    wire run,done,old_en,run2,done2,new_en;
    reg [55:0] sample;
    integer seed=14213;
    integer cycle=0, i, k, n=0, out, drops=0;
    reg emit=0;
    always #4 clk=~clk;
    always @(posedge clk) begin
        // Synchronous RAM model for both MACs. Includes valid disparities.
        sample<={8'hc3,5'b00101,old_rd,3'b001,old_rd,old_rd,old_rd,old_rd};
        cycle<=cycle+1;
    end
    reference_mac_v12 #(.CAL_ID(32'h7c43e10a),.EPOCH(16'd99),.CALIBRATED(1)) old_unit(
       clk,rst,start,cert,meta,run,done,old_rd,sample,old_en,old_data);
    contest_mac_v9 #(.CAL_ID(32'h7c43e10a),.EPOCH(16'd99),.CALIBRATED(1)) new_unit(
       clk,rst,start,cert,meta,run2,done2,new_rd,sample,new_en,new_data);
    always @(negedge clk) if(!rst)begin
        if ({run,done,old_rd,old_en}!=={run2,done2,new_rd,new_en})
            $fatal(1,"cycle interface %d",cycle);
        if(old_en) begin
            if(old_data!==new_data || (^new_data)===1'bx)
                $fatal(1,"octet mismatch or X cycle %d octet %d",cycle,n);
            if(emit)begin
                $fwrite(out,"%c",new_data);
                n=n+1;
            end
        end
    end
    task change;
        integer j;
        begin
            meta={$random(seed),$random(seed),$random(seed)};
            for(j=0;j<16;j=j+1)cert[32*j+:32]=$random(seed);
        end
    endtask
    initial begin
        out=$fopen("emitted.bin","wb");
        if(!out)$fatal(1,"open");
        repeat(5)@(negedge clk);
        for(i=0;i<72;i=i+1)begin
            // Launch a packet; at each possible header/body boundary test abort.
            rst=0;
            #1;change();
            meta[95:64]=32'h1a2b3c00+i;
            meta[63:48]=(i%3==0)?16'd1599:i*21;
            meta[47:32]=16'hfff0+i;
            meta[31:0]=32'h12345678+i;
            for(k=0;k<64;k=k+1)cert[8*k+:8]=k+i;
            emit=i>=8;
            n=0;
            start=1;
            @(negedge clk);#1;start=0;
            if(!run)$fatal(1,"missing grant");
            k=0;
            while(!done && !rst)begin
                change();
                if(i<8&&((i==0&&k==0)||(i==1&&k==1)||(i==2&&k==49)||
                          (i==3&&k==82)||(i==4&&k==145)||(i==5&&k==146)||
                          (i==6&&k==1000)||(i==7&&k==1493)))begin
                    rst=1;
                    drops=drops+1;
                end
                @(negedge clk);#1;
                k=k+1;
                if(k>1550)$fatal(1,"timeout");
            end
            if(i>=8 && (n!=1494 || k!=1506))$fatal(1,"length or cadence %d %d",n,k);
            emit=0;
            if(i<8) repeat(3)@(negedge clk);
            else repeat(i%4)@(negedge clk);
        end
        if(drops!=8)$fatal(1,"abort count");
        $fclose(out);
        $display("PASS 64 packets 8 aborts %d cycles",cycle);
        $finish;
    end
endmodule
