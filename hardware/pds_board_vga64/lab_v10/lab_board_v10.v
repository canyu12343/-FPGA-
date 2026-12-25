// Isolated bench use only. No DDR, no image, no assignments to camera data.
module lab_board_v10(
 input wire clk,rstn, output wire uart_tx,output wire [7:0] led,
 output wire cam1_reset,cam2_reset,rstn_out,mdc,txc,txctl,
 output wire [3:0] txd, inout wire mdio
);
 wire pix,tx,locked,rst,trst;
 io_clocks_v8 clocks(clk,pix,tx,locked);
 reset_v8 core(clk,!locked || !rstn,rst);
 reset_v8 eth(tx,!locked || !rstn,trst);
 reg [22:0] por;
 always @(posedge clk) if(rst) por<=0;else if(!por[22]) por<=por+1'b1;
 assign rstn_out=por>=23'd1350000;
 wire init_rst=rst || !por[22];
 assign cam1_reset=0;
 assign cam2_reset=0;
 wire [4:0] op,pa;
 wire [15:0] value;
 wire tick,ta,link,found;
 lab_phy_v10 phy(clk,init_rst,mdc,mdio,link,found,tick,ta,op,pa,value);
 wire [3:0] stage;
 wire [23:0] gray;
 wire [7:0] octet;
 wire tx_en;
 lab_emitter_v10 emitter(tx,trst,link,tx_en,octet,stage,gray);
 lab_meter_v10 meter(clk,init_rst,link,found,ta,tick,op,pa,value,stage,gray,uart_tx);
 assign led={link,found,locked,por[22],stage};
 GTP_ODDR_E1 ethclock(.CLK(tx),.D0(1'b1),.D1(1'b0),.CE(1'b1),.RS(1'b0),.Q(txc));
 GTP_ODDR_E1 ethctl(.CLK(tx),.D0(tx_en),.D1(tx_en),.CE(1'b1),.RS(1'b0),.Q(txctl));
 genvar i;
 generate for(i=0;i<4;i=i+1) begin: ethernet
   GTP_ODDR_E1 ethdata(.CLK(tx),.D0(octet[i]),.D1(octet[i+4]),.CE(1'b1),.RS(1'b0),.Q(txd[i]));
 end endgenerate
endmodule
