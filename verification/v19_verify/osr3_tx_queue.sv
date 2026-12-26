`timescale 1ps/1ps
module osr3_tx_queue;
    `include "binding.vh"
    reg clk=0,tx=0,run_tx=1;
    always #18519 clk=!clk;
    always #4000 if(run_tx)tx=!tx;
    reg rst=1,trst=1,link=1;
    reg open_frame=0,accept=0,cancel=0,valid=0,sof=0,eol=0;
    reg [31:0] fid;
    reg signed [15:0] skew;
    reg [55:0] pixel;
    reg [511:0] certificate;
    wire active,complete,failed,tx_en;
    wire [31:0] commits,rejects,overruns;
    wire [7:0] octet;
    osr3_queue_v19 #(.CAL_ID(CAL),.SWAP(1),.PREFIX(PFX),
        .STEP(STEP),.ORIGIN_X(OX),.ORIGIN_Y(OY),.F_B(FB)) dut(
        clk,rst,open_frame,accept,cancel,fid,skew,valid,sof,eol,pixel,
        certificate,active,complete,failed,commits,rejects,overruns,
        tx,trst,link,tx_en,octet);
    reg [55:0] source[0:PIXELS-1];
    integer file,log,ticks,seen,mark,bytes,cut_bytes,drains,peak,peak_stress;
    integer overlap;
    reg [5:0] terminal_slot;
    reg prior;
    integer phase=0;
    wire [5:0] occupancy=dut.wp-dut.rp;
    always @(negedge tx)begin
        ticks=ticks+1;
        if(!trst && phase!=0)begin
            if(dut.mac_fault || occupancy>32)$fatal(1,"tx fault");
            if(phase==1 && occupancy>peak)peak=occupancy;
            if(phase==3 && occupancy>peak_stress)peak_stress=occupancy;
            if(dut.start && dut.pacing_drain)drains=drains+1;
            if(phase==2)begin
                if(tx_en)begin
                    cut_bytes=cut_bytes+1;
                    if(cut_bytes==200)link=0;
                    if(cut_bytes>210)$fatal(1,"transmit resumed in a broken frame");
                end
                if(!link && !dut.cable[2] && !dut.send)link=1;
            end else begin
                if(tx_en)begin
                    if(^octet===1'bx)$fatal(1,"unknown GMII byte");
                    if(!prior)begin mark=ticks;bytes=0;end
                    $fwrite(file,"%c",octet);
                    bytes=bytes+1;
                end else if(prior)begin
                    if(bytes!=1478)$fatal(1,"length %0d",bytes);
                    $fdisplay(log,"%0d %0d %0d",phase,mark,bytes);
                    seen=seen+1;
                end
                prior=tx_en;
            end
        end
    end
    task reset_both;
        begin
            rst=1;trst=1;run_tx=1;valid=0;accept=0;cancel=0;open_frame=0;
            repeat(6)@(negedge clk);rst=0;
            repeat(3)@(negedge tx);trst=0;
            repeat(5)@(negedge clk);
        end
    endtask
    task admit(input [31:0] id,input signed [15:0] shift);
        begin
            fid=id;skew=shift;open_frame=1;@(negedge clk);open_frame=0;
            if(!active)$fatal(1,"admission");
        end
    endtask
    task close_frame(input integer commit);
        begin
            accept=commit!=0;cancel=commit==0;
            @(negedge clk);accept=0;cancel=0;
            if(active || complete || failed)$fatal(1,"release");
        end
    endtask
    task raster(input integer n,input [7:0] mask,input integer blank);
        integer i;
        begin
            for(i=0;i<n;i=i+1)begin
                valid=1;sof=i==0;eol=i%640==639;
                pixel=source[i%PIXELS]^{48'd0,mask};
                @(negedge clk);
                if(failed)$fatal(1,"raster failed at %0d",i);
                valid=0;
                if(blank && eol && i+1<n)repeat(666)@(negedge clk);
            end
            sof=0;eol=0;
        end
    endtask
    task wait_empty;
        integer n;
        begin
            n=0;
            while(dut.wp!=dut.rp || dut.issue || dut.busy || !dut.empty || dut.done)begin
                @(negedge tx);n=n+1;
                if(n>=100000)$fatal(1,"FIFO retirement");
            end
            repeat(10)@(negedge clk);
        end
    endtask
    task pause_tx;
        begin @(negedge tx);#1;run_tx=0;@(negedge clk);end
    endtask
    task invalid_first(input [31:0] id,input [55:0] data,input first,last);
        begin
            admit(id,0);pixel=data;sof=first;eol=last;valid=1;
            @(negedge clk);valid=0;sof=0;eol=0;
            if(!failed)$fatal(1,"malformed pixel");
            close_frame(1);
        end
    endtask
    initial begin
        $readmemh("raster.hex",source);
        file=$fopen("gmii.bin","wb");log=$fopen("slots.txt","w");
        if(!file || !log)$fatal(1,"outputs");
        ticks=0;seen=0;peak=0;peak_stress=0;cut_bytes=0;drains=0;prior=0;
        certificate=~CERT;
        reset_both;
        invalid_first(1,{8'h43,16'd0,32'd0},1,0);
        invalid_first(2,{8'h00,16'd6144,32'd0},1,0);
        invalid_first(3,{8'h01,16'd700,32'd0},1,0);
        invalid_first(4,0,0,0);
        invalid_first(5,0,1,1);
        admit(6,2);if(!failed)$fatal(1,"skew");close_frame(1);
        admit(7,0);raster(1,0,0);close_frame(1);
        admit(7,0);if(!failed)$fatal(1,"repeated ID");close_frame(0);
        admit(6,0);if(!failed)$fatal(1,"old ID");close_frame(0);
        if(rejects!=9 || commits!=0 || dut.wp!=0)$fatal(1,"negative controls");
        pause_tx;
        admit(8,0);raster(32*288,0,0);
        if(!dut.full || occupancy!=32)$fatal(1,"capacity");
        valid=1;pixel=source[0];@(negedge clk);valid=0;
        if(!failed || overruns!=1)$fatal(1,"full backpressure");
        close_frame(0);
        if(rejects!=10 || commits!=0)$fatal(1,"failed frame accepted");
        reset_both;
        phase=1;
        // Leave half a pair unpaired after a cancelled prefix. The next
        // frame starts while the prior frame is still draining.
        admit(32'hfffffffe,1);raster(865,8'h35,0);close_frame(0);
        admit(32'hffffffff,-1);raster(PIXELS,0,1);
        if(FULL)begin
            if(!complete || dut.index!=1066 || dut.addr!=0 || dut.odd)
                $fatal(1,"terminal dimensions");
            terminal_slot=dut.wp;
            repeat(8)@(negedge clk);
            // 3 prior blocks + 1066 ordinary tags, modulo the Gray ring.
            if(terminal_slot!=45 || dut.wp!=terminal_slot || commits!=0)
                $fatal(1,"terminal visible before acceptance");
            certificate=CERT;close_frame(1);certificate=~CERT;
            if(dut.wp!=terminal_slot+1'b1)$fatal(1,"missing terminal tag");
        end else close_frame(0);
        // Start the next frame without waiting for the previous slot to
        // leave the MAC. Its first block and the old tail must coexist.
        admit(0,0);raster(289,8'hb6,0);overlap=occupancy;
        if(overlap<2)$fatal(1,"no frame overlap");
        close_frame(0);
        wait_empty;
        if(seen!=4+NOMINAL || commits!=FULL || rejects!=3-FULL || overruns)
            $fatal(1,"nominal counts %0d %0d",seen,commits);
        phase=2;
        // Check loss during GMII and no restart at ordinal 1.
        admit(1,0);raster(2*288,8'h79,0);close_frame(0);wait_empty;
        if(cut_bytes<200 || cut_bytes>210 || !link || !dut.armed)$fatal(1,"cable recovery");
        phase=3;
        // Accumulate 27 slots before allowing the local TX clock to resume.
        pause_tx;
        admit(2,0);raster(27*288,8'hd2,0);close_frame(0);
        run_tx=1;wait_empty;
        if(!drains || peak_stress!=27 || seen!=31+NOMINAL || overruns)
            $fatal(1,"emergency drain");
        $fclose(file);$fclose(log);
        $display("QUEUE %0d %0d %0d %0d %0d %0d %0d %0d %0d",
                 seen,peak,peak_stress,drains,cut_bytes,commits,rejects,overruns,overlap);
        $finish;
    end
endmodule
