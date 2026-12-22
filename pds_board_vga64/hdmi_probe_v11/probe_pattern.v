// Self-contained positive sync video. The bright marker advances one stripe
// every 15 frames so a frozen picture is visually distinguishable.
module probe_pattern #(parameter FULL=0)(
    input pix, input rst, output reg [23:0] colour, output reg de,
    output reg hs, output reg vs, output reg frame_toggle
);
    localparam W=FULL ? 1920 : 1280, H=FULL ? 1080 : 720;
    localparam N=FULL ? 2200 : 1650, M=FULL ? 1125 : 750;
    localparam HS0=FULL ? 2008 : 1390, HS1=FULL ? 2052 : 1430;
    localparam VS0=FULL ? 1084 : 725, VS1=FULL ? 1089 : 730;
    reg [11:0] x;
    reg [10:0] y;
    reg [3:0] subframe;
    reg [2:0] phase;
    reg [2:0] stripe;
    reg active, hsync, vsync, border, mark, line_last, raster_last;
    wire [2:0] rgb = 3'd7-stripe;
    wire [23:0] bars = {{8{rgb[0]}},{8{rgb[1]}},{8{rgb[2]}}};
    wire [23:0] marker = phase==stripe ? 24'hffffff : 24'h182336;
    wire [23:0] content = border ? 24'hffffff : mark ? marker : bars;
    always @(posedge pix) begin
        if (rst) begin
            x<=0; y<=0; subframe<=0; phase<=0; frame_toggle<=0;
            line_last<=0; raster_last<=0;
            active<=0; hsync<=0; vsync<=0; border<=0; mark<=0; stripe<=0;
            colour<=0; de<=0; hs<=0; vs<=0;
        end else begin
            // Decode one cycle early to keep x/y compares out of the
            // marker, frame count and synchronous counter resets.
            line_last<=x==N-2;
            raster_last<=x==N-2 && y==M-1;
            if (line_last) begin
                x<=0;
                if (raster_last) begin
                    y<=0;
                    frame_toggle<=~frame_toggle;
                    if (subframe==14) begin subframe<=0; phase<=phase+1'b1; end
                    else subframe<=subframe+1'b1;
                end else y<=y+1'b1;
            end else x<=x+1'b1;
            active<=x<W && y<H;
            hsync<=x>=HS0 && x<HS1;
            vsync<=y>=VS0 && y<VS1;
            border<=x<4 || x>=W-4 || y<4 || y>=H-4;
            mark<=y>=H-64;
            stripe<=x<W/8 ? 0 : x<2*W/8 ? 1 : x<3*W/8 ? 2 : x<4*W/8 ? 3 :
                    x<5*W/8 ? 4 : x<6*W/8 ? 5 : x<7*W/8 ? 6 : 7;
            de<=active; hs<=hsync; vs<=vsync;
            colour<=active ? content : 24'd0;
        end
    end
endmodule

// Only a toggling bit crosses domains. The receiver counts completed rasters
// locally. A frame count is not a measurement of a receiver or of its lock.
module probe_report #(parameter FULL=0, PERIOD=6750000, UART_DIV=234)(
    input clk, input rst, input frame_toggle, input [5:0] step,
    input [2:0] fault, input [7:0] echo_value, input [7:0] status,
    input [15:0] samples, output uart_tx
);
    reg [2:0] sync;
    reg [15:0] frames;
    reg [22:0] timer;
    reg [103:0] data;
    reg [3:0] remaining;
    reg [7:0] seq, checksum, octet;
    reg tx_start;
    wire busy;
    uart_tx_8n2 #(.CLK_DIV(UART_DIV)) serial(clk,rst,tx_start,octet,busy,uart_tx);
    function [7:0] crc8;
        input [7:0] previous;
        input [7:0] payload;
        reg [7:0] c;
        integer i;
        begin
            c=previous^payload;
            for(i=0;i<8;i=i+1)
                c=c[7] ? {c[6:0],1'b0}^8'h07 : {c[6:0],1'b0};
            crc8=c;
        end
    endfunction
    always @(posedge clk) begin
        tx_start<=0;
        if (rst) begin
            sync<=0; frames<=0; timer<=0; data<=0; remaining<=0;
            seq<=0; checksum<=0; octet<=0;
        end else begin
            sync<={sync[1:0],frame_toggle};
            if (sync[2]!=sync[1]) frames<=frames+1'b1;
            if (timer!=0) timer<=timer-1'b1;
            if (!busy && !tx_start) begin
                if (remaining!=0) begin
                    octet<=remaining==1 ? checksum : data[103:96];
                    checksum<=crc8(checksum,data[103:96]);
                    data<={data[95:0],8'd0};
                    remaining<=remaining-1'b1;
                    tx_start<=1;
                end else if (timer==0) begin
                    data<={8'ha5,8'h73,8'd1,(FULL ? 8'd1 : 8'd0),2'd0,step,5'd0,fault,
                           echo_value,status,samples,frames,seq};
                    remaining<=14;
                    checksum<=0;
                    seq<=seq+1'b1;
                    timer<=PERIOD-1;
                end
            end
        end
    end
endmodule
