// Private D6 03 diagnostic stream. 58 bytes with the V7 offsets.
// diag[7] = sticky overflow, diag[6] = pair event, status[7] = replay event.
// A pair and a replay on the same edge share one snapshot with both tags.
// Neither a replay nor a heartbeat can impersonate a new camera pair.
module diag_uart_v9 #(
    parameter integer UART_DIV=29, QUIET_CYC=16777216
)(
    input wire clk,rst,pair_event,replay_event,
    input wire [383:0] payload, // bytes 8..55, little endian
    input wire [7:0] flags,
    input wire [5:0] diag,
    input wire [6:0] status,
    output wire uart_tx,
    output reg overflow
);
    reg [23:0] quiet;
    reg [1:0] level;
    reg [447:0] head,tail,shift;
    reg active;
    reg [5:0] idx;
    wire busy;
    wire heartbeat=(quiet==QUIET_CYC-1) && !active && !busy && level==0;
    wire push=pair_event || replay_event || heartbeat;
    wire pop=!active && level!=0;
    wire [447:0] record={payload,replay_event,status,1'b0,pair_event,diag,flags,8'd58,32'h03D655AA};
    wire send_byte=active && !busy;
    wire [15:0] crc;
    wire [7:0] data=idx<56 ? shift[7:0] : idx==56 ? crc[7:0] : crc[15:8];
    crc16_ccitt ccitt(.clk(clk),.rst_n(!rst),.clr(pop),.valid(send_byte && idx<56),
                      .data_byte(data),.crc_out(crc),.crc_next());
    uart_tx_8n2 #(.CLK_DIV(UART_DIV)) tx(.clk(clk),.rst(rst),.tx_start(send_byte),
                      .tx_data(data),.tx_busy(busy),.tx_pin(uart_tx));

    always @(posedge clk)begin
        if(rst)begin
            quiet<=0;level<=0;overflow<=0;active<=0;idx<=0;
            head<=0;tail<=0;shift<=0;
        end else begin
            if(push)quiet<=0;
            else if(quiet<QUIET_CYC-1)quiet<=quiet+1'b1;
            // Two waiting slots in addition to the active UART shifter.
            // Explicit shift on simultaneous pop/push avoids RAM collision modes.
            case ({push,pop})
                2'b10:begin
                    if(level==0)begin head<=record;level<=1;end
                    else if(level==1)begin tail<=record;level<=2;end
                    else overflow<=1;
                end
                2'b01:begin head<=tail;level<=level-1'b1;end
                2'b11:begin
                    if(level==1)head<=record;
                    else begin head<=tail;tail<=record;end
                end
                default: ;
            endcase
            if(pop)begin
                shift<={head[447:56],overflow,head[54:0]};idx<=0;active<=1;
            end else if(send_byte)begin
                shift<=shift>>8;
                if(idx==57)active<=0;
                else idx<=idx+1'b1;
            end
        end
    end
endmodule
