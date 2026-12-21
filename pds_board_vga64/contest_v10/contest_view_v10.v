// Triple-buffered QVGA taps for a 720p60 timing raster. A single mailbox
// notifies the reader of a complete bank. The writer never catches the reader:
// write=(read+1)%3 or (read+2)%3 while one publication is unacknowledged.
// Even with a stopped HDMI pixel clock the Ethernet path keeps running.
module contest_view_v10(
    input clk,rst,launch,commit,abort_frame,valid,
    input [7:0] luma,input [15:0] disparity,
    output reg [31:0] published,skipped,
    input pix,prst,bars,output reg [23:0] rgb,output reg de,hs,vs,live
);
    (* syn_ramstyle="block_ram" *) reg [8:0] b0[0:76799],b1[0:76799],b2[0:76799];
    reg [1:0] writer,reader;
    reg pub,ack,capture;
    (* ASYNC_REG="TRUE" *) reg [2:0] a_sync,p_sync,bar;
    reg [9:0] col;
    reg [8:0] row;
    reg [16:0] ptr;
    // Display-only companding: 0..16 -> 1/8 pixel, 16..48 -> 1/2,
    // 48..96 -> 1 pixel. Zero and invalid are black. Wire Q6 is unchanged.
    wire [7:0] level=(disparity==0 || disparity>=6144) ? 8'd0 :
                     disparity<1024 ? (disparity<8 ? 8'd1 : disparity[10:3]) :
                     disparity<3072 ? (8'd96+{1'b0,disparity[11:5]}) : (8'd144+{1'b0,disparity[12:6]});
    // Only the local display uses this 9-bit format. 4-bit luma, 5-bit
    // companded range with code zero reserved. Network pixels are unchanged.
    wire [11:0] y15={luma,4'b0}-{4'b0,luma}+12'd128;
    wire [4:0] q5=level==0 ? 5'b0 : level[7:3]+5'd1;
    wire [8:0] pair={q5,y15[11:8]};
    wire tap=capture && valid && !col[0] && !row[0] && ptr<76800;
    always @(posedge clk) begin
        if(tap && writer==0)b0[ptr]<=pair;
        if(tap && writer==1)b1[ptr]<=pair;
        if(tap && writer==2)b2[ptr]<=pair;
    end
    always @(posedge clk) begin
        if(rst) begin
            writer<=1;pub<=0;capture<=0;col<=0;row<=0;ptr<=0;
            a_sync<=0;published<=0;skipped<=0;
        end else begin
            a_sync<={a_sync[1:0],ack};
            if(launch) begin capture<=1;col<=0;row<=0;ptr<=0;end
            else if(abort_frame)capture<=0;
            else if(commit) begin
                capture<=0;
                if(capture && ptr==76800 && col==0 && row==480 && pub==a_sync[2])begin
                    pub<=~pub;writer<=(writer==2) ? 0 : writer+1'b1;
                    published<=published+1'b1;
                end else skipped<=skipped+1'b1;
            end else if(capture && valid) begin
                if(tap)ptr<=ptr+1'b1;
                if(col==639) begin col<=0;row<=row+1'b1;end
                else col<=col+1'b1;
            end
        end
    end
    reg [10:0] x;
    reg [9:0] y,sub;
    reg [16:0] base;
    // Prefetch one pixel earlier. The next 320-word base is prepared
    // inside horizontal blanking. The memory and mux then take one clock
    // each. Data, DE, sync and mailbox acknowledgement stay cycle exact.
    wire [9:0] sub_next=(x==639 || x>=1279) ? 0 : sub+1'b1;
    wire [16:0] ra=base+sub_next[9:1];
    reg [8:0] w0,w1,w2;
    (* syn_preserve=1 *) reg [8:0] sample;
    always @(posedge pix) begin
        w0<=b0[ra];w1<=b1[ra];w2<=b2[ra];
        sample<=(reader==0)?w0:(reader==1)?w1:w2;
    end
    wire [7:0] shade={2{sample[3:0]}};
    wire [7:0] v=sample[8:4]==0 ? 8'b0 : {sample[8:4],3'b0}-8'd4;
    function [23:0] palette;
        input [7:0] value;
        reg [7:0] f;
        begin
            f={value[5:0],value[5:4]};
            case(value[7:6])
                0:palette=value==0 ? 24'd0 : {8'd0,f,8'hff};
                1:palette={8'd0,8'hff,~f};
                2:palette={f,8'hff,8'd0};
                3:palette={8'hff,~f,8'd0};
            endcase
        end
    endfunction
    reg [3:0] age;
    reg d,h,s,side,window,pattern;
    reg [2:0] color;
    always @(posedge pix) begin
        if(prst)begin
            x<=0;y<=0;reader<=0;ack<=0;live<=0;age<=15;sub<=0;base<=0;p_sync<=0;bar<=0;
            rgb<=0;de<=0;hs<=0;vs<=0;d<=0;h<=0;s<=0;side<=0;window<=0;pattern<=0;color<=0;
        end else begin
            p_sync<={p_sync[1:0],pub};bar<={bar[1:0],bars};
            x<=x==1649 ? 0 : x+1'b1;
            sub<=sub_next;
            if(x==1648) begin
                if(y==749)base<=0;
                else if(y>=120 && y<599 && y[0])base<=base+320;
            end
            if(x==1649) begin
                y<=y==749 ? 0 : y+1'b1;
                if(y==749)begin
                    if(ack!=p_sync[2]) begin
                        reader<=reader==2 ? 0 : reader+1'b1;
                        ack<=p_sync[2];live<=1;age<=0;
                    end else if(age<12)age<=age+1'b1;
                    else live<=0;
                end
            end
            side<=x>=640;window<=y>=120 && y<600;pattern<=bar[2] || !live;
            color<=x<160?7:x<320?6:x<480?3:x<640?2:x<800?5:x<960?4:x<1120?1:0;
            d<=x<1280 && y<720;h<=x>=1390 && x<1430;s<=y>=725 && y<730;
            de<=d;hs<=h;vs<=s;
            if(!d)rgb<=0;
            else if(pattern)rgb<={{8{color[2]}},{8{color[1]}},{8{color[0]}}};
            else if(!window)rgb<=0;
            else rgb<=side ? palette(v) : {3{shade}};
        end
    end
endmodule
