// Synthesize no part of this file. Exercise the writer and async handoff,
// then compare one *continuous* 720p raster including blanking and sync.
// Skip blank time only in isolated state tests, never inside the main raster.
module tb_panel_v16;
    reg clk=0,pix=0,rst=1,prst=1,launch=0,commit=0,abort_frame=0,valid=0;
    reg [7:0] luma=0,confidence=0;
    reg [15:0] disparity=0;
    reg [207:32] cert=0;
    wire [31:0] published,skipped;
    wire [23:0] rgb;
    wire de,hs,vs,live;
    reg bars=0;
    contest_view_v11 dut(clk,rst,launch,commit,abort_frame,valid,luma,disparity,
        confidence,cert,published,skipped,pix,prst,bars,rgb,de,hs,vs,live);
    reg [8:0] packed_cell[0:76799];
    reg [23:0] expected[0:921599];
    reg [207:32] samples[0:2];
    integer i,j,x,y,addr,good,bin,sx,sy,index;
    task automatic tick;
        begin #2;clk=1;#2;clk=0;end
    endtask
    task automatic scan;
        begin #3;pix=1;#3;pix=0;end
    endtask
    task automatic jump;
        input integer tx,ty;
        begin dut.x=tx;dut.y=ty;scan();end
    endtask
    task automatic patch;
        input integer tx,ty;
        input [23:0] color;
        integer k;
        begin
            for(k=10;k>=0;k=k-1)jump(tx-k,ty);
            jump(tx+1,ty);
            if(!de || rgb!==color)$fatal(1,"probe (%d,%d)=%h wanted %h",tx,ty,rgb,color);
        end
    endtask
    initial begin
        $readmemh("cells.hex",packed_cell);
        $readmemh("vector.hex",samples);
        $readmemh("raster.hex",expected);
        repeat(4)begin tick();scan();end
        rst=0;prst=0;
        launch=1;tick();launch=0;
        valid=1;repeat(65)tick();valid=0;commit=1;tick();commit=0;
        if(published!==0 || skipped!==1)$fatal(1,"short page escaped");
        launch=1;tick();launch=0;valid=1;
        for(y=0;y<480;y=y+1)for(x=0;x<640;x=x+1)begin
            addr=320*(y/2)+x/2;
            luma=packed_cell[addr][3:0]*17;
            bin=packed_cell[addr][8:4];
            confidence=bin==0 ? 0 : 8'h42;
            disparity=bin==0 ? 0 : bin<17 ? (bin-1)*64+32 :
                      bin<25 ? (bin-13)*256+128 : (bin-19)*512+256;
            tick();
        end
        valid=0;cert=samples[0];commit=1;tick();commit=0;cert=0;tick();
        if(published!==1 || skipped!==1)$fatal(1,"publish");
        repeat(12)scan();
        if(live!==0)$fatal(1,"early live");
        jump(1649,749);
        if(!live || dut.reader!==1 || dut.hud.active!==samples[0])$fatal(1,"unpaired image or certificate");
        // Isolated cadence sequence. Present 42 completed handoffs over 60
        // boundaries, including the final one. This also wraps the 3 banks.
        for(j=0;j<60;j=j+1)begin
            dut.p_sync[2]=dut.ack^(((j+1)*42/60)!=(j*42/60));
            jump(1649,749);
            if(j<59 && dut.hud.ribbon.rate_ok)$fatal(1,"warmup");
        end
        if(dut.reader!==1 || dut.hud.ribbon.rate!==8'h42 || !dut.hud.ribbon.rate_ok)
            $fatal(1,"lost carry or wrong bank");
        $display("PASS chain 307200 ingress, short page refused, token aligned, 42 distinct swaps counted");
        // End the accelerated fixture. Published toggle and ACK must agree.
        if(dut.ack!==dut.pub || dut.x!==0 || dut.y!==0)$fatal(1,"not settled");
        scan();good=0;
        for(i=0;i<1237500;i=i+1)begin
            scan();sx=i%1650;sy=i/1650;
            if(de!==(sx<1280 && sy<720) || hs!==(sx>=1390 && sx<1430) ||
               vs!==(sy>=725 && sy<730))$fatal(1,"scan error at %d %d",sx,sy);
            if(de)begin
                index=1280*sy+sx;
                if(rgb!==expected[index])
                    $fatal(1,"RGB (%d,%d) DUT=%h expected=%h",sx,sy,rgb,expected[index]);
                good=good+1;
            end else if(rgb!==0)$fatal(1,"outside DE");
            if(sx==1279 && (sy==119 || sy==599 || sy==719))
                $display("PASS continuous through line %d actual=%d",sy,good);
        end
        if(good!=921600 || !live)$fatal(1,"active size");

        // Negative vectors. A corrupted certificate cannot leak old digits.
        dut.hud.active=samples[1];
        for(i=0;i<17;i=i+1)jump(i,1);
        if(dut.hud.has!==0)$fatal(1,"out-of-range coordinate");
        patch(96,672,24'h091420);
        patch(709,692,24'h5f8099);
        dut.hud.active=samples[2];
        for(i=0;i<17;i=i+1)jump(i,1);
        if(dut.hud.has!==1 || dut.hud.x_bcd!==16'h9999 ||
           dut.hud.y_bcd!==16'h0000 || dut.hud.z_bcd!==16'h9999)
            $fatal(1,"limit digits");
        repeat(13)jump(1649,749);
        if(live!==0)$fatal(1,"stale image");
        patch(792,32,24'hffc361);
        patch(709,692,24'h5f8099);
        patch(124,360,24'h06101a);
        patch(855,360,24'h06101a);
        if(dut.hud.ribbon.rate_ok!==0)$fatal(1,"stale fps");
        bars=1;repeat(6)scan();
        patch(200,365,24'hffff00);
        bars=0;repeat(6)scan();
        patch(200,365,24'h06101a);
        $display("PASS 1237500 cycles 921600 RGB, HS VS DE, stale and invalid, manual pattern");
        $finish;
    end
endmodule
