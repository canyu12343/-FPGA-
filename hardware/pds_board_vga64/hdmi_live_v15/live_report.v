module live_report #(parameter PERIOD=6750000, UART_DIV=234)(
    input clk, input rst, input frame_toggle, input [5:0] step,
    input [2:0] fault, input [7:0] echo_value, input [7:0] status,
    input [15:0] samples, input first, second, input [7:0] flags, bad, output uart_tx
);
    reg [2:0] sync;
    reg [15:0] frames,lcount,rcount;
    reg [2:0] ls,rs;
    reg [15:0] meta,health;
    reg [22:0] timer;
    reg [143:0] data;
    reg [4:0] remaining;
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
            sync<=0; frames<=0; ls<=0;rs<=0;lcount<=0;rcount<=0;meta<=0;health<=0; timer<=0; data<=0; remaining<=0;
            seq<=0; checksum<=0; octet<=0;
        end else begin
            sync<={sync[1:0],frame_toggle};
            ls<={ls[1:0],first};rs<={rs[1:0],second};
            meta<={flags,bad};health<=meta;
            if(ls[2]!=ls[1]) lcount<=lcount+1'b1;
            if(rs[2]!=rs[1]) rcount<=rcount+1'b1;
            if (sync[2]!=sync[1]) frames<=frames+1'b1;
            if (timer!=0) timer<=timer-1'b1;
            if (!busy && !tx_start) begin
                if (remaining!=0) begin
                    octet<=remaining==1 ? checksum : data[143:136];
                    checksum<=crc8(checksum,data[143:136]);
                    data<={data[135:0],8'd0};
                    remaining<=remaining-1'b1;
                    tx_start<=1;
                end else if (timer==0) begin
                    data<={8'ha5,8'h75,8'd1,health[15:8],2'd0,step,5'd0,fault,
                           echo_value,status,samples,frames,lcount,rcount,health[7:0],seq};
                    remaining<=19;
                    checksum<=0;
                    seq<=seq+1'b1;
                    timer<=PERIOD-1;
                end
            end
        end
    end
endmodule
