// Short, TX-only MAC and PHY characterization on a dedicated cable.
// Never a camera source. L10T and UDP 52012 are deliberately incompatible
// with OSC9. A completed sweep stays silent until the next physical reset.
module lab_emitter_v10 #(parameter integer STEP_BIT=30)(
  input wire tx,trst,link,
  output wire tx_en,output wire [7:0] octet,output wire [3:0] stage,
  output reg [23:0] gray
);
 reg [2:0] admit;
 reg [STEP_BIT+3:0] age;
 reg [16:0] delay;
 reg [23:0] launched,group;
 reg [10:0] idx;
 reg [3:0] phase;
 reg start;
 wire busy,done;
 assign stage=age[STEP_BIT+3:STEP_BIT];
 wire broadcast=phase==5 || phase==6;
 reg [16:0] spacing;
 always @* case(stage)
  1,6:spacing=17'd125000;
  2:spacing=17'd12500;
  3:spacing=17'd4167;
  4,5:spacing=17'd2604;
  default:spacing=0;
 endcase
 wire online=admit[2] && !trst;
 wire active=online && spacing!=0 && phase==stage;
 wire [95:0] meta={4'b0,phase,group,5'd0,idx,16'h0000,8'h00,launched};
 wire [7:0] addr;
 wire [55:0] data={8'h96,8'h0f,8'ha5,8'h5a,8'hc3,8'h3c,8'h69};
 lab_mac_v10 source(.clk(tx),.rst(trst || !online),.start(start),
   .broadcast(broadcast),.cert(512'd0),.meta(meta),.busy(busy),.done(done),.address(addr),
   .sample(data),.en(tx_en),.data(octet));
 wire [23:0] next=launched+1'b1;
 always @(posedge tx) begin
   if(trst) begin
     admit<=0;age<=0;delay<=0;launched<=0;group<=0;idx<=0;gray<=0;phase<=0;start<=0;
   end else begin
     admit<={admit[1:0],link}; start<=0;
     if(!age[STEP_BIT+3])age<=age+1'b1;
     if(phase!=stage && !busy && !start) begin
        phase<=stage;group<=0;idx<=0;delay<=0;
     end else if(start && online) begin
        launched<=next;gray<=next^(next>>1);
        if(idx==1599) begin group<=group+1'b1;idx<=0;end else idx<=idx+1'b1;
        delay<=spacing-2;
     end else if(delay!=0)delay<=delay-1'b1;
     else if(!busy && active)start<=1;
   end
 end
endmodule

module lab_meter_v10 #(parameter integer PERIOD=270000)(
 input wire clk,rst,link,found,read_ta,read_tick,
 input wire [4:0] op,phy,
 input wire [15:0] value,
 input wire [3:0] stage,
 input wire [23:0] gray,
 output wire tx
);
 reg [15:0] a,b,gbsr,mode,last,txcr,page;
 reg [7:0] faults;
 reg [4:0] recent;
 reg [15:0] drops;
 reg [15:0] rounds;
 reg [23:0] s1,s2;
 reg [3:0] p1,p2,p3;
 reg [18:0] timer;
 reg [15:0] seq;
 reg prev;
 reg over;
 reg [239:0] report;
 reg [5:0] bytes;
 reg go;
 reg [7:0] crc;
 function [7:0] update;
   input [7:0] old,data;
   integer i;reg [7:0] t;
   begin
     t=old^data;
     for(i=0;i<8;i=i+1)t=t[7] ? ((t<<1)^8'h07):(t<<1);
     update=t;
   end
 endfunction
 wire busy;
 uart_tx_8n2 #(.CLK_DIV(29)) uart(clk,rst,go,bytes==1 ? crc:report[7:0],busy,tx);
 // Sample MDIO only after the final data bit. Shadow registers are from
 // the last observation of each register and can span different polls.
 always @(posedge clk) begin
   if(rst) begin
     a<=0;b<=0;gbsr<=0;mode<=0;last<=0;txcr<=0;page<=0;faults<=0;recent<=0;
     prev<=0;drops<=0;rounds<=0;s1<=0;s2<=0;p1<=0;p2<=0;p3<=0;
     timer<=0;seq<=0;report<=0;bytes<=0;go<=0;over<=0;crc<=0;
   end else begin
     s1<=gray;s2<=s1;p1<=stage;p2<=p1;p3<=p2;prev<=link;
     if(prev && !link)drops<=drops+1'b1;
     if(read_tick)begin
       recent<=op;
       case(op)
         4,6:txcr<=value;
         3,8,13,16:page<=value;
         9:a<=value;
         10:b<=value;
         11:gbsr<=value;
         14:mode<=value;
         17:begin last<=value;rounds<=rounds+1'b1;end
         default:begin end
       endcase
       if(!read_ta && (op!=0 || found) && faults!=8'hff)faults<=faults+1'b1;
     end
     go<=0;
     if(timer==PERIOD-1)begin
       timer<=0;
       if(bytes!=0)over<=1;
       else begin
          report<={8'he7,s2,page,txcr,last,mode,gbsr,b,a,rounds,drops,
                    faults,3'b0,recent,3'b0,phy,over,(p2==p3),found,link,p3,seq,16'h4ba5};
          bytes<=30;crc<=0;
          seq<=seq+1'b1;
       end
     end else begin
       timer<=timer+1'b1;
       if(go)begin report<={8'b0,report[239:8]};bytes<=bytes-1'b1;crc<=update(crc,report[7:0]);end
       else if(bytes!=0 && !busy)go<=1;
     end
   end
 end
endmodule
