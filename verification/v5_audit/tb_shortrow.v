module tb_shortrow;
reg clk=0,rst=0,v=0,s=0,e=0,q=0;reg [7:0] px;
wire ov,good;wire[7:0] val;
always #5 clk=~clk;
remap_bilinear #(.IMG_W(8),.IMG_H(4),.BUF_ROWS(4)) dut(.clk(clk),.rst_n(rst),.in_valid(v),.in_sof(s),.in_eol(e),.in_data(px),.qry_valid(q),.qry_sof(1'b0),.qry_eol(1'b0),.qry_px_q4(16'sd80),.qry_py_q4(16'sd0),.out_valid(ov),.out_rect_valid(good),.out_data(val));
integer i;
always @(negedge clk)if(ov)$display("short row: x5 y0 had no current sample, rect_valid=%0d data=%0d old=55",good,val);
initial begin repeat(4)@(negedge clk);rst=1;
 for(i=0;i<32;i=i+1)begin v=1;s=i==0;e=i%8==7;px=55;@(negedge clk);end
 for(i=0;i<11;i=i+1)begin v=1;s=i==0;e=(i==2||i==10);px=123;@(negedge clk);end
 v=0;s=0;e=0; q=1;@(negedge clk);q=0;repeat(8)@(negedge clk);$finish;end endmodule
