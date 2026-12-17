module tb_ccl_limits;
reg clk=0,rst_n=0,vin=0,sof=0,eol=0; always #5 clk=~clk;
reg [15:0] q;
wire done,found,ov;wire[19:0] area;
localparam W=512,H=16;
ccl_3d_locator #(.IMG_W(W),.IMG_H(H)) dut(.clk(clk),.rst_n(rst_n),
.in_valid(vin),.in_sof(sof),.in_eol(eol),.in_disp_q4(q),
.cfg_d_min_q4(16'd100),.cfg_d_max_q4(16'd900),.cfg_min_area(16'd1),.cfg_iir_en(1'b0),
.cfg_plane_en(1'b0),.cfg_plane_a_q16(24'd0),.cfg_plane_b_q16(24'd0),.cfg_plane_c_q16(32'd0),.cfg_plane_margin_q4(16'd0),
.out_valid(done),.out_found(found),.out_area(area),.out_lbl_overflow(ov));
integer n,x,y,t,fulls,wraps,stored;
always @(posedge clk) if(rst_n) begin
 if(dut.rf_full) fulls=fulls+1;
 if(dut.mst==13 && dut.pick_k==0) wraps=wraps+1;
end
task run;
input integer labels;
input integer rows;
begin
 rst_n=0; repeat(4) @(negedge clk); rst_n=1; fulls=0;wraps=0;
 for(y=0;y<H;y=y+1)for(x=0;x<W;x=x+1)begin
 vin=1;sof=(x==0 && y==0);eol=(x==W-1);q=(y<rows && x<2*labels && x%2==0)?16'd250:16'hffff;
 @(negedge clk);end
 vin=0;sof=0;eol=0;t=0;
 while(!done && t<12000)begin @(negedge clk); t=t+1; end
 stored=0; for(n=1;n<=dut.max_alloc_lbl;n=n+1) if(dut.lbl_inited[n]) stored=stored+dut.stats_ram[n][115:96]; $display("expected=%0d stored=%0d",rows*labels,stored);
 $display("labels=%0d rows=%0d done=%d mst=%d wraps=%0d max=%d cycles=%0d full_cycles=%0d ov=%d found=%d area=%0d area_4=%0d",labels,rows,done,dut.mst,wraps,dut.max_alloc_lbl,t,fulls,ov,found,area,dut.out_obj_area[79:60]);
end endtask
initial begin run(254,1);run(255,1);run(256,1);run(240,16);$finish;end
endmodule

