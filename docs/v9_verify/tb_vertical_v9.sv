// Reference runs one complete relative SGM step per accepted token.
module tb_vertical_v9;
  reg clk=0, rst_n=0, valid=0,boundary=0;
  always #5 clk=~clk;
  reg [575:0] prev,cost,s1_cost=0;
  reg [6:0] p2;
  wire [671:0] result;
  reg [671:0] next_want=0,expectation=0,sampled=0;
  reg s1_v=0,p0d_v=0;
  sgm_vertical_v9 calc(clk,rst_n,valid,boundary,prev,p2,s1_cost,result);
  integer n,i,m,a,b,seed=79451,tokens=0,edges=0,pauses=0;
  always @(posedge clk) begin
    if(!rst_n)begin
      s1_v<=0; p0d_v<=0; sampled<=0; s1_cost<=0;expectation<=0;
    end else begin
      s1_v<=valid;
      if(valid) s1_cost<=cost;
      p0d_v<=s1_v;
      sampled<=result;
      expectation<=next_want;
    end
  end
  reg [671:0] stage,ref_stage=0;
  initial begin
    prev=0;cost=0;p2=0;
    repeat(3) @(negedge clk);
    for(n=0;n<4096;n=n+1)begin
      rst_n=n!=128 && n!=532;
      valid=n<95 || n%5!=0;
      boundary=(n%23==0 || n==1 || n==129);
      p2=n%45;
      for(i=0;i<96;i=i+1)begin
        prev[i*6+:6]=n<65 ? n : $urandom(seed);
        cost[i*6+:6]=n<65 ? 63 : $urandom(seed);
      end
      if(n>=70 && n<=165)prev[(n-70)*6+:6]=0;
      // A first-row BRAM result can be X. Its cost is still deterministic.
      if(boundary)prev='x;
      for(i=0;i<96;i=i+1)begin
        m=prev[i*6+:6]; a=127;b=127;
        if(i)a=prev[(i-1)*6+:6]+8;
        if(i<95)b=prev[(i+1)*6+:6]+8;
        if(a<m)m=a;if(b<m)m=b;if(p2<m)m=p2;
        stage[7*i+:7]=cost[6*i+:6]+(boundary?0:m);
      end
      next_want=ref_stage;
      if(!rst_n)ref_stage=0;
      else if(valid)ref_stage=stage;
      @(negedge clk);
      if(p0d_v)begin
        if(sampled!==expectation || ^sampled===1'bx)$fatal(1,"vertical mismatch %d",n);
        tokens=tokens+1;
      end
      if(valid && rst_n && boundary)edges=edges+1;
      if(!valid)pauses=pauses+1;
    end
    valid=0;next_want=ref_stage;
    @(negedge clk);
    if(p0d_v && sampled!==expectation)$fatal(1,"drain");
    tokens=tokens+p0d_v;
    $display("PASS sgm_vertical_v9 tokens=%d boundaries=%d pauses=%d",tokens,edges,pauses);
    $finish;
  end
endmodule

