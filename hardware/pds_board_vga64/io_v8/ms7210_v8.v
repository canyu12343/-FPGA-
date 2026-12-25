// MS7210 script from the board reference. Open-drain bus, low address byte first.
// One bit per 4 quarter cycles. Abort a failed attempt with STOP and retry from reset script.
module ms7210_v8 #(parameter Q=68, parameter SETTLE=3400000)(
 input clk, input rst, inout scl, inout sda, output reg ready,output reg fault);
 reg [6:0] tick;
 reg [21:0] wait_ctr;
 reg [5:0] index;
 reg [31:0] bits;
 reg [3:0] state;
 reg [2:0] bitcnt;
 reg [1:0] bytecnt;
 reg drive_scl,drive_sda,nack;
 reg [2:0] attempts;
 assign scl=drive_scl ? 1'b0 : 1'bz;
 assign sda=drive_sda ? 1'b0 : 1'bz;
 wire [23:0] cmd;
 ms7210_rom_v8 rom(index,cmd);
 reg [14:0] stuck;
 always @(posedge clk) begin
   if(rst) begin
     state<=0; tick<=0; wait_ctr<=SETTLE; index<=0; attempts<=0;
     ready<=0; fault<=0; drive_scl<=0; drive_sda<=0; nack<=0; stuck<=0;
     bytecnt<=0; bitcnt<=0; bits<=0;
   end else if(!ready && !fault) begin
    if(wait_ctr!=0) wait_ctr<=wait_ctr-1'b1;
    else if(tick!=0) tick<=tick-1'b1;
    else begin
      tick<=Q-1;
      if(!drive_scl && (!scl || (state==0 && !sda))) begin
        if(&stuck) begin fault<=1;drive_scl<=0;drive_sda<=0; end
        else stuck<=stuck+1'b1;
      end else begin
       stuck<=0;
       case(state)
        0: begin drive_sda<=1; bits<={8'hb2,cmd[15:8],cmd[23:16],cmd[7:0]};
           bytecnt<=0; bitcnt<=0; nack<=0; state<=1; end
        1: begin drive_scl<=1; state<=2; end
        2: begin drive_sda<=~bits[31]; state<=3; end
        3: begin drive_scl<=0; state<=4; end
        4: state<=5;
        5: begin drive_scl<=1; bits<={bits[30:0],1'b0};
           bitcnt<=bitcnt+1'b1; state<=bitcnt==7 ? 6 : 2; end
        6: begin drive_sda<=0; state<=7; end
        7: begin drive_scl<=0; state<=8; end
        8: begin nack<=sda; state<=9; end
        9: begin drive_scl<=1; bytecnt<=bytecnt+1'b1;
             state<=(nack || bytecnt==3) ? 10 : 2; end
        10: begin drive_sda<=1; state<=11; end
        11: begin drive_scl<=0; state<=12; end
        12: begin drive_sda<=0; state<=13; end
        13: begin
           if(nack) begin
             if(attempts==3) fault<=1;
             else begin attempts<=attempts+1'b1; index<=0;wait_ctr<=SETTLE;end
           end else if(index==48) ready<=1;
           else begin index<=index+1'b1; if(index==18) wait_ctr<=SETTLE;end
           state<=0;
        end
        default: begin fault<=1;drive_scl<=0;drive_sda<=0;end
       endcase
      end
    end
   end
 end
endmodule
