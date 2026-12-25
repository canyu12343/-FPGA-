// Passive OSC9 time witness. Neither RX nor TX can drive the stereo core.
// 27 MHz, 921600 nominal, 8N2. A5 39 legacy reports still have priority.
// A5 3A, id, token, left_tick[31:0], CRC16 -> A5 3B, same body,
// FPGA time at validated request, CRC16. Integers LSB first. CRC-CCITT
// initial FFFF, no reflection, over the complete message excluding its CRC.
module latency_uart_v9(
    input wire clk,rst,uart_rx,output wire uart_tx,
    input wire sample,input wire [159:0] telemetry,
    input wire committed,input wire [31:0] fid,stamp,
    input wire [63:0] now_tick
);
    function [15:0] update_crc;
        input [15:0] prior;
        input [7:0] ch;
        reg [15:0] x;
        integer j;
        begin
            x=prior^{ch,8'b0};
            for(j=0;j<8;j=j+1)
                x=x[15] ? {x[14:0],1'b0}^16'h1021 : {x[14:0],1'b0};
            update_crc=x;
        end
    endfunction

    (* ASYNC_REG="TRUE" *) reg [2:0] sync;
    reg [4:0] wait_rx;
    reg [3:0] bit_rx;
    reg [7:0] byte_rx;
    reg byte_v,byte_err,wait_idle;
    always @(posedge clk)begin
        if(rst)begin sync<=7;wait_rx<=0;bit_rx<=0;byte_rx<=0;byte_v<=0;byte_err<=0;wait_idle<=0;end
        else begin
            sync<={sync[1:0],uart_rx};
            byte_v<=0;byte_err<=0;
            if(wait_idle)begin
                // A break is one bad character, not an indefinite train of starts.
                if(sync[2])wait_idle<=0;
            end else if(bit_rx==0)begin
                if(!sync[2])begin bit_rx<=1;wait_rx<=14;end
            end else if(wait_rx!=0)wait_rx<=wait_rx-1'b1;
            else begin
                wait_rx<=28;
                if(bit_rx==1)bit_rx<=sync[2] ? 0:2;
                else if(bit_rx<=9)begin
                    byte_rx<={sync[2],byte_rx[7:1]};
                    bit_rx<=bit_rx+1'b1;
                end else begin
                    byte_v<=sync[2];byte_err<=!sync[2];wait_idle<=!sync[2];
                    bit_rx<=0;
                end
            end
        end
    end

    reg [3:0] index;
    reg [16:0] idle;
    reg [15:0] in_crc;
    reg [7:0] lo;
    reg [95:0] payload;
    reg checked;
    reg [63:0] arrival;
    always @(posedge clk)begin
        if(rst)begin
            index<=0;idle<=0;checked<=0;in_crc<=16'hffff;
            lo<=0;payload<=0;arrival<=0;
        end else begin
            checked<=0;
            if(byte_err || idle>=81000)begin idle<=0;index<=0;end
            else if(byte_v)begin
                idle<=0;
                if(index==0 || (index==1 && byte_rx!=8'h3a))begin
                    index<=(byte_rx==8'ha5) ? 1:0;
                    in_crc<=update_crc(16'hffff,8'ha5);
                end else if(index<=13)begin
                    index<=index+1'b1;
                    in_crc<=update_crc(in_crc,byte_rx);
                    if(index>=2)payload<={byte_rx,payload[95:8]};
                end else if(index==14)begin lo<=byte_rx;index<=15;end
                else begin
                    checked<={byte_rx,lo}==in_crc;
                    arrival<=now_tick;
                    index<=0;
                end
            end else if(index!=0)idle<=idle+1'b1;
        end
    end

    // One response per committed frame. A stale request, wrong timestamp,
    // corrupt packet, or request for a cancelled frame gets no response.
    // The sensor supplies the low 32 ticks. Reconstruct the full start time
    // while committing a fresh frame. Never revalidate a stale entry on a
    // later 2^32-tick wrap while a camera is stopped.
    wire [31:0] start_epoch=now_tick[63:32]-{31'd0,(stamp>now_tick[31:0])};
    wire [31:0] requested_epoch=arrival[63:32]-{31'd0,(payload[95:64]>arrival[31:0])};
    wire fresh=(now_tick[31:0]-stamp)<=32'd5400000 &&
               (now_tick[63:32]!=0 || stamp<=now_tick[31:0]);
    wire recent=(arrival[31:0]-payload[95:64])<=32'd5400000;
    wire busy;
    reg start,have_report,have_reply;
    reg [159:0] report;
    reg [175:0] reply,stream;
    reg [4:0] left;
    reg [1:0] tail;
    reg [7:0] ch;
    reg [15:0] out_crc;
    // A ready legacy status always has priority. Never overwrite a pending
    // validated reply. If full, keep the new ticket eligible for a retry.
    wire taking_reply=!busy && !start && left==0 && tail==0 && !have_report;
    wire [3:0] matches_request;
    wire valid=checked && recent && (!have_reply || taking_reply) && (|matches_request);
    genvar bank;
    generate for(bank=0;bank<4;bank=bank+1)begin : g_ticket
        // Physically independent registers. Both the insert decoder and the
        // equality comparator have a constant destination in each instance.
        reg occupied;
        reg [95:0] ticket;
        wire replacing=committed && fid[1:0]==bank;
        assign matches_request[bank]=occupied && !replacing && payload[1:0]==bank &&
            ticket=={requested_epoch,payload[95:64],payload[31:0]};
        always @(posedge clk)begin
            if(rst)occupied<=0;
            else if(replacing)begin
                occupied<=fresh;
                ticket<={start_epoch,stamp,fid};
            end else if(valid && payload[1:0]==bank)occupied<=0;
        end
    end endgenerate

    uart_tx_8n2 sender(clk,rst,start,ch,busy,uart_tx);
    always @(posedge clk)begin
        if(rst)begin
            start<=0;have_report<=0;have_reply<=0;
            left<=0;tail<=0;ch<=0;out_crc<=16'hffff;
        end else begin
            start<=0;
            if(!busy && !start)begin
                if(left!=0)begin
                    start<=1;ch<=stream[7:0];stream<=stream>>8;
                    out_crc<=update_crc(out_crc,stream[7:0]);
                    left<=left-1'b1;
                end else if(tail!=0)begin
                    start<=1;ch<=(tail==2) ? out_crc[7:0]:out_crc[15:8];
                    tail<=tail-1'b1;
                end else if(have_report)begin
                    stream<={16'd0,report};left<=20;have_report<=0;
                end else if(have_reply)begin
                    stream<=reply;left<=22;tail<=2;out_crc<=16'hffff;have_reply<=0;
                end
            end
            if(sample)begin report<=telemetry;have_report<=1;end
            if(valid)begin reply<={arrival,payload,16'h3ba5};have_reply<=1;end
        end
    end
endmodule
