// Run via hdmi_guard_test.py. No programming or UART/board access.
module GRS_INST;
    wire GRSNET=1'b1;
endmodule

module hdmi_guard_wire_test;
    reg clk=0,rst=1,quiet=0,en=0;
    reg [7:0] d=0;
    wire pass,silent;
    wire [7:0] out;
    hdmi_guard_tx e(clk,rst,quiet,en,d,pass,out,silent);
    initial forever #5 clk=~clk;
    integer applied=0,n=0;
    task automatic packet;
        input integer tag,length,change;
        input bad;
        integer j;
        begin
            for(j=0;j<length;j=j+1)begin
                en=1;
                d=(j*11)&255;
                case(j)
                    50:d=8'h4f;51:d=8'h53;52:d=8'h43;53:d=bad ? 0 : 8'h39;
                    58:d=tag>>8;59:d=tag[7:0];60:d=8'h06;61:d=8'h40;
                    78:d=(tag==1599) ? 8'h0f:8'h0e;
                    default:d=(j*11)&255;
                endcase
                if(change==j)quiet=!quiet;
                @(negedge clk);
                if(silent!==applied[0] || pass!==!applied ||
                   out!==(applied ? 8'd0:d))$fatal(1,"partial payload at %0d",j);
            end
            en=0;d=8'hff;
            if(length==1494 && tag==1599 && !bad)applied=quiet;
            repeat(12)begin
                @(negedge clk);
                if(out!==0 || pass!==0 || silent!==applied[0])$fatal(1,"IFG or boundary");
            end
            n=n+1;
        end
    endtask
    initial begin
        repeat(8)@(negedge clk);rst=0;
        packet(128,1494,1407,0);
        packet(1599,1400,-1,0);
        packet(1599,1494,-1,1);
        packet(1599,1494,-1,0);
        packet(0,1494,63,0);
        packet(1599,1494,-1,0);
        packet(0,1494,-1,0);
        $display("PASS OSC9 intact boundaries, silent IFG, prefix recovery, %0d segments",n);
        $finish;
    end
endmodule

module hdmi_guard_pad_test;
    reg clk=0,rst=1,phase=0;
    reg [26:0] pixels=0;
    wire pin,selected;
    wire [26:0] pads;
    hdmi_guard_pads dut(clk,rst,phase,pixels,pin,pads,selected);
    integer t;
    reg [26:0] half0,half1,older,current;
    reg requested;
    initial begin
        older=0;current=0;half0=0;half1=0;
        for(t=0;t<360;t=t+1)begin
            rst=t<6;
            phase=t>=80 && t<245;
            requested=(t>=92 && t<262);
            pixels=(t>=90 && t<97)||(t>=260 && t<270) ? 27'd1 : {1'b1,$random};
            if((t<90 || t>=97) && (t<260 || t>=270))pixels[26]=1;
            #5;clk=1;#2;
            if(t>5 && (pin!==0 || pads!==half0))$fatal(1,"D0 %0d %h %h",t,pads,half0);
            #3;clk=0;#2;
            if(t>5 && (pin!==1 || pads!==half1))$fatal(1,"D1 %0d %h %h",t,pads,half1);
            if(t>5 && selected!==((t>=91)&&(t<261)))$fatal(1,"phase outside blank %0d",t);
            half0=(t<7) ? 0 : ((t>=93 && t<263) ? older:current);
            half1=(t<7) ? 0 : current;
            older=current;current=rst ? 0:pixels;
        end
        $display("PASS 27 ODDR data/sync pads, both launch phases, continuous clock");
        $finish;
    end
endmodule

module hdmi_guard_uart_test;
    reg clk=0,rst=1,rx=1;
    wire can,cmd,tx;
    wire [7:0] op;
    wire [15:0] nonce;
    wire [175:0] reply={136'd0,nonce,op,16'h5fa5};
    hdmi_guard_rx decoder(clk,rst,rx,can,cmd,op,nonce);
    latency_uart_v9 mux(clk,rst,rx,tx,1'b0,160'd0,1'b0,32'd0,32'd0,
       64'd0,1'b0,176'd0,176'd0,cmd,reply,can);
    initial forever #5 clk=~clk;
    integer received=0,sent=0;
    reg [191:0] response;
    always @(negedge clk)begin
        if(cmd)received=received+1;
        if(mux.start)begin
            response[sent*8+:8]=mux.ch;sent=sent+1;
        end
    end
    task automatic emit;
        input [7:0] data;
        input error_stop;
        integer j;
        begin
            rx=0;repeat(29)@(negedge clk);
            for(j=0;j<8;j=j+1)begin rx=data[j];repeat(29)@(negedge clk);end
            rx=1;repeat(29)@(negedge clk);
            rx=!error_stop;repeat(29)@(negedge clk);
            rx=1;repeat(2)@(negedge clk);
        end
    endtask
    task automatic message;
        input [127:0] frame;
        input integer stop,pause;
        integer j;
        begin
            for(j=0;j<16;j=j+1)begin
                emit(frame[j*8+:8],stop==j);
                if(pause==j)repeat(82000)@(negedge clk);
            end
            repeat(50)@(negedge clk);
        end
    endtask
    initial begin
        repeat(6)@(negedge clk);rst=0;repeat(10)@(negedge clk);
        message(128'h@BADCRC@,-1,-1);
        message(128'h@BADSIG@,-1,-1);
        message(128'h@BADINV@,-1,-1);
        message(128'h@BADOP@,-1,-1);
        message(128'h@VALID@,7,-1);
        message(128'h@VALID@,-1,7);
        if(received!=0 || sent!=0)$fatal(1,"unrequested command");
        message(128'h@VALID@,-1,-1);
        repeat(9000)@(negedge clk);
        if(received!=1 || sent!=24 || response!==192'h@ACK@)
           $fatal(1,"command %0d %0d %h",received,sent,response);
        $display("PASS UART 8N2, timeout, bad frame rejection, reply CRC and nonce");
        $finish;
    end
endmodule

module hdmi_guard_scan_test;
    reg pix=0, rst=1;
    reg [26:0] video=0;
    reg [2:0] request=0;
    wire [26:0] data;
    wire phase,snap;
    wire [5:0] flags;
    hdmi_guard_pixels view(pix,rst,request,video,data,phase,snap,flags);
    integer x,y,f,number;
    reg [23:0] rgb,want;
    reg [2:0] syncs;
    reg old_snap;
    initial begin
        repeat(4)begin #2;pix=1;#2;pix=0;end
        rst=0;number=0;old_snap=0;
        for(f=0;f<4;f=f+1)
        for(y=0;y<750;y=y+1)
        for(x=0;x<1650;x=x+1)begin
            if(x==177 && y==324)request=(f==0 ? 3'b101 : f==1 ? 3'b010 : 0);
            syncs={x<1280 && y<720,x>=1390 && x<1430,y>=725 && y<730};
            if(f==2 && x==100 && y==10)syncs[2]=0;
            rgb=syncs[2]?24'hf3e7d2:24'd0;
            video={rgb,syncs};
            #2;pix=1;#2;pix=0;
            want=f==1 ? (rgb&24'hf0f0f0) : f==2 ? (rgb&24'hc0c0c0):rgb;
            if(data!=={want,syncs})$fatal(1,"mid-scan mode or displaced data %d %d",x,y);
            if(old_snap!=snap)begin
                old_snap=snap;number=number+1;
                case(number)
                    1:if(flags!==6'b101110)$fatal(1,"first health sample %b",flags);
                    2:if(flags!==6'b010111)$fatal(1,"bad pulse not caught %b",flags);
                    3:if(flags!==6'b000110)$fatal(1,"monitor failed to recover %b",flags);
                    default:$fatal(1,"unexpected scan");
                endcase
            end
        end
        if(number!=3)$fatal(1,"missing scans");
        $display("PASS full 720p timing, masks, pulse fault and clean recovery");
        $finish;
    end
endmodule
