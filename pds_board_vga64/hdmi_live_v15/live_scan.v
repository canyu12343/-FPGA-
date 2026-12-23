// 1280x720p60. Two 320x240 images replicated 2x. No camera signal
// participates in sync or in pixel clock generation. Latch changes in blank.
module live_scan(
    input pix,reset,input [1:0] request,output reg [1:0] mode,
    output blank,output reg frame_toggle,output [16:0] read_addr,
    input [7:0] l,r,input ll,rl,output reg [26:0] pixels
);
    reg [10:0] x;
    reg [9:0] y;
    reg [16:0] base;
    reg [8:0] idx;
    reg [1:0] m1,m2,m3;
    reg [6:0] pipe0,pipe1;
    assign blank=(x==1649 && y==749);
    wire active=x<1280 && y<720;
    wire image=y>=120 && y<600 && x<1280;
    wire rail=y==118 || y==601 || (x>=638 && x<=641 && image);
    wire border=x==0 || x==1279 || y==0 || y==719;
    assign read_addr=image ? base+idx : 17'd0;
    wire [7:0] shade=pipe1[3] ? r : l;
    wire is_live=pipe1[3] ? rl : ll;
    wire [23:0] tint=pipe1[3] ? 24'heca845 : 24'h42d7cb;
    wire [23:0] rgb=pipe1[0] ? 24'hd0d0d0 : pipe1[1] ? tint :
        pipe1[2] && is_live ? {3{shade}} : 24'h081824;
    always @(posedge pix) begin
        if(reset) begin
            x<=0;y<=0;idx<=0;base<=0;pipe0<=0;pipe1<=0;pixels<=0;
            m1<=0;m2<=0;m3<=0;mode<=0;frame_toggle<=0;
        end else begin
            m1<=request;m2<=m1;m3<=m2;
            if(x==1649) begin
                x<=0;
                if(y==749) begin y<=0;base<=0;frame_toggle<=~frame_toggle;end
                else begin
                    y<=y+1'b1;
                    if(y>=120 && y<599 && y[0]) base<=base+17'd320;
                end
            end else x<=x+1'b1;
            if(x==639 || x>=1279) idx<=0;
            else if(x[0]) idx<=idx+1'b1;
            if(x==1500 && y==740 && m2==m3) mode<=m3;
            pipe0<={active,(x>=1390 && x<1430),(y>=725 && y<730),
                     (x>=640),image,rail,border};
            pipe1<=pipe0;
            pixels<={pipe1[6] ? (mode[1] ? rgb & 24'hf0f0f0 : rgb) : 24'd0,pipe1[6:4]};
        end
    end
endmodule

// Only the volatile display test is controllable. A5 5A (70 + mode) ~code.
// 115200 8N2 at 27 MHz, check both stops and bound the inter-byte interval.
module live_mode #(parameter DIV=234)(
    input clk,rst,rx,output reg [1:0] request
);
    reg [2:0] s;
    reg [7:0] wait_c,octet;
    reg [3:0] n;
    reg [23:0] hist;
    reg [16:0] gap;
    always @(posedge clk) begin
        if(rst) begin
            n<=0;wait_c<=0;hist<=0;request<=0;s<=7;gap<=0;octet<=0;
        end else begin
            s<={s[1:0],rx};
            if(gap==0) hist<=0; else gap<=gap-1'b1;
            if(n==0) begin
                if(!s[2]) begin n<=1;wait_c<=DIV/2-1;end
            end else if(wait_c!=0) wait_c<=wait_c-1'b1;
            else begin
                n<=n+1'b1;wait_c<=DIV-1;
                if(n==1 && s[2]) n<=0;
                if(n>=2 && n<=9) octet<={s[2],octet[7:1]};
                if(n>=10 && !s[2]) begin n<=0;hist<=0;end
                else if(n==11) begin
                    n<=0;gap<=17'h1ffff;hist<={hist[15:0],octet};
                    if(gap!=0 && hist[23:8]==16'ha55a && hist[7:2]==6'h1c &&
                       octet==~hist[7:0]) request<=hist[1:0];
                end
            end
        end
    end
endmodule
