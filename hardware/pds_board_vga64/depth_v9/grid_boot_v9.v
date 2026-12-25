// The local ROM uses the same stop-and-wait validator as external calibration.
// A chunk ACK never substitutes for the final verified grid installation.
module grid_boot_v9 #(parameter ROM_FILE="grid_boot.hex",parameter BYTES=10268)(
    input clk,rst,ack,installed,fault,
    output reg valid,sop,eop,output reg [7:0] data,
    output reg ready,failed,output reg [7:0] received
);
    (* syn_romstyle="block_rom" *) reg [7:0] mem[0:BYTES-1];
    initial $readmemh(ROM_FILE,mem);
    reg [15:0] address,age;
    reg [10:0] which;
    reg [2:0] state;
    localparam INIT=0,TX=1,WAIT_ACK=2,VERIFY=3,HOLD=4;
    wire last=address==BYTES-1;
    wire stop=last || which==1033;
    always @(posedge clk) data<=mem[address];
    always @(posedge clk) begin
        if(rst) begin
            valid<=0;sop<=0;eop<=0;address<=0;which<=0;age<=0;
            received<=0;state<=INIT;ready<=0;failed<=0;
        end else begin
            valid<=0;sop<=0;eop<=0;
            if(fault || failed || &age || (ack && state!=WAIT_ACK)) begin
                failed<=1;ready<=0;state<=HOLD;
            end else case(state)
                INIT: begin age<=age+1'b1;if(age==31)begin state<=TX;age<=0;end end
                TX: begin
                    valid<=1;sop<=which==0;eop<=stop;which<=which+1'b1;
                    if(stop) state<=WAIT_ACK;
                    else address<=address+1'b1;
                end
                WAIT_ACK: if(ack)begin
                    received<=received+1'b1;age<=0;which<=0;
                    if(last)state<=VERIFY;
                    else begin address<=address+1'b1;state<=TX;end
                end else age<=age+1'b1;
                VERIFY: if(installed)begin ready<=1;state<=HOLD;age<=0;end
                        else age<=age+1'b1;
                HOLD: if(!installed)begin failed<=1;ready<=0;end
                default:begin failed<=1;ready<=0;state<=HOLD;end
            endcase
        end
    end
endmodule
