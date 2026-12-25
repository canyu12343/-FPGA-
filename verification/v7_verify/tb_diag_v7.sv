`timescale 1ns/1ps
// Packet transport test only. Replay arithmetic is independently covered by tb_p2.
module tb_diag_v7;
 reg clk=0,rn=0;
 always #5 clk=~clk;
 dual_uart_v7 #(.UART_DIV(3)) dut(.clk(clk),.rstn(rn),.key(1'b1),.uart_rx(1'b1),
   .cam1_vsync(1'b0),.cam2_vsync(1'b0),.cam1_pclk(clk),.cam2_pclk(clk),
   .cam1_href(1'b0),.cam2_href(1'b0),.cam1_data(8'd0),.cam2_data(8'd0));
 integer n=0;
 always @(posedge clk) if (dut.tx_go) begin
    $write("%02x",dut.tx_byte_r); n=n+1;
    if(n==58)begin $display(""); $finish; end
 end
 initial begin
   repeat(8) @(negedge clk);rn=1;repeat(8) @(negedge clk);
   force dut.flags=8'h3b;
   force dut.line_left=1800; force dut.line_right=1801;
   force dut.pair_dline=-1; force dut.pair_dt_cyc=-1800;
   force dut.pair_id=102;
   force dut.frozen_pair_id=101;force dut.capture_id=1;
   force dut.vts_locked=1;force dut.frozen_valid=1;
   force dut.points=19200; force dut.replay_cnt=1;
   force dut.rep_crc=16'h55bd; force dut.crc_l=16'ha501; force dut.crc_r=16'h3d44;
   force dut.rep_done=1; @(negedge clk);force dut.rep_done=0;
   repeat(4000) @(negedge clk);$fatal(1,"timeout");
 end
endmodule
