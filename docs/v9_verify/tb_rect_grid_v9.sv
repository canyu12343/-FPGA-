// Original signed grid memory + Q8 residual rectifier. Test oracle is a
// separately generated signed, pixel-by-pixel integer calculation.
`timescale 1ns/1ps
module tb_rect_grid_v9 #(parameter W=160,H=120,ROWS=32,LAG=13,BUBBLES=1);
    localparam GW=(W+15)/16+1, GH=(H+15)/16+1, N=W*H;
    reg clk=0,rst_n=0;
    always #5 clk=!clk;
    reg [31:0] grid_data [0:GW*GH-1];
    reg [7:0] image [0:N-1];
    reg [40:0] reference [0:N-1];
    reg wr=0;
    reg [7:0] gx,gy;
    reg [31:0] word_in;
    reg si=0,sf=0,se=0;
    reg [7:0] pixel;
    reg rq=0,rf=0,re=0;
    wire g_valid,g_sof,g_eol;
    wire signed [15:0] dx,dy;
    wire valid,sof,eol,rc,sync_error;
    wire [7:0] result;
    wire [31:0] missed,poisoned,collisions;
    grid_lut_interp #(.IMG_W(W),.IMG_H(H)) lookup(
      .clk(clk),.rst_n(rst_n),.lut_wr_en(wr),.lut_wr_gx(gx),.lut_wr_gy(gy),
      .lut_wr_sx_q4(word_in[15:0]),.lut_wr_sy_q4(word_in[31:16]),
      .in_valid(rq),.in_sof(rf),.in_eol(re),.out_valid(g_valid),
      .out_sof(g_sof),.out_eol(g_eol),.out_px_q4(dx),.out_py_q4(dy));
    remap_residual_v9 #(.IMG_W(W),.IMG_H(H),.BUF_ROWS(ROWS)) dut(
      .clk(clk),.rst_n(rst_n),.in_valid(si),.in_sof(sf),.in_eol(se),.in_data(pixel),
      .qry_valid(g_valid),.qry_sof(g_sof),.qry_eol(g_eol),.qry_dx_q8(dx),.qry_dy_q8(dy),
      .out_valid(valid),.out_sof(sof),.out_eol(eol),.out_data(result),.out_rect_valid(rc),
      .out_miss_cnt(missed),.out_poison_cnt(poisoned),.out_coll_cnt(collisions),.out_sync_fault(sync_error));
    reg [7:0] pipeline=0;
    integer gs=0,outputs=0,accepted=0,bubbles=0;
    always @(posedge clk) begin
        if(!rst_n) pipeline<=0;
        else pipeline<={pipeline[6:0],rq};
        #1;
        if(rst_n) begin
            if(g_valid!==pipeline[3] || valid!==pipeline[7])
                $fatal(1,"valid alignment %b %b %b",pipeline,g_valid,valid);
            if(g_valid) begin
                if(gs>=N || g_sof!==(gs==0) || g_eol!==((gs%W)==W-1) || {dy,dx}!==reference[gs][31:0])
                    $fatal(1,"grid mismatch index=%0d got=%h want=%h",gs,{dy,dx},reference[gs][31:0]);
                gs=gs+1;
            end
            if(valid) begin
                if(outputs>=N || sof!==(outputs==0) || eol!==((outputs%W)==W-1) ||
                     {rc,result}!==reference[outputs][40:32])
                    $fatal(1,"pixel %0d got=%h want=%h",outputs,{rc,result},reference[outputs][40:32]);
                outputs=outputs+1;
                if(rc) accepted=accepted+1;
            end else if({rc,sof,eol,result}!==11'd0) $fatal(1,"stale output");
            if(sync_error!==0) $fatal(1,"raster fault %0d",gs);
        end
    end
    integer i,t,j;
    initial begin
        $readmemh("grid.hex",grid_data);
        $readmemh("image.hex",image);
        $readmemh("gold.hex",reference);
        repeat(4) @(negedge clk); rst_n=1;
        for(i=0;i<GW*GH;i=i+1)begin
            @(negedge clk);
            wr=1;gx=i%GW;gy=i/GW;word_in=grid_data[i];
        end
        @(negedge clk);wr=0;
        t=0;
        for(i=0;i<N+W*LAG;i=i+1)begin
            if(BUBBLES && (i%71==1 || i%131==0 || i%53==9))begin
                @(negedge clk);si=0;sf=0;se=0;rq=0;rf=0;re=0;
                bubbles=bubbles+1;
            end
            @(negedge clk);
            si=(i<N);sf=(i==0);se=si&&(i%W==W-1);pixel=si?image[i]:0;
            j=i-W*LAG;
            rq=(j>=0);rf=(j==0);re=rq&&((j%W)==W-1);
            if(rq)t=t+1;
        end
        @(negedge clk);si=0;sf=0;se=0;rq=0;rf=0;re=0;
        repeat(12) @(negedge clk);
        if(t!=N || outputs!=N || gs!=N || missed!==0 || poisoned!==0 || collisions!==0)
            $fatal(1,"token count or unexpected RAM fault %d %d %d %d",outputs,missed,poisoned,collisions);
        $display("PASS Q8 size=%0dx%0d nodes=%0d tokens=%0d trusted=%0d bubbles=%0d lag=%0d rows=%0d",
                 W,H,GW*GH,outputs,accepted,bubbles,LAG,ROWS);
        $finish;
    end
endmodule

module tb_q8_protect_v9;
    localparam W=8,H=8;
    reg clk=0,rst_n=0;
    always #5 clk=!clk;
    reg si=0,sf=0,se=0,qi=0,qf=0,qe=0;
    reg [7:0] value=8'hff;
    reg signed [15:0] dx=0,dy=0;
    wire valid,sof,eol,rc,sync_error;
    wire [7:0] data;
    wire [31:0] missed,poisoned,collisions;
    remap_residual_v9 #(.IMG_W(W),.IMG_H(H),.BUF_ROWS(4)) dut(
      .clk(clk),.rst_n(rst_n),.in_valid(si),.in_sof(sf),.in_eol(se),.in_data(value),
      .qry_valid(qi),.qry_sof(qf),.qry_eol(qe),.qry_dx_q8(dx),.qry_dy_q8(dy),
      .out_valid(valid),.out_sof(sof),.out_eol(eol),.out_data(data),.out_rect_valid(rc),
      .out_miss_cnt(missed),.out_poison_cnt(poisoned),.out_coll_cnt(collisions),.out_sync_fault(sync_error));
    integer tests=0;
    task idle;
      begin @(negedge clk); si=0;sf=0;se=0;qi=0;qf=0;qe=0; end
    endtask
    task row(input integer y,input integer count,input integer mark);
      integer j;
      begin
        for(j=0;j<count;j=j+1) begin
          idle();
          si=1;sf=(y==0&&j==0);se=(mark&&j==count-1);
        end
      end
    endtask
    task ask(input bit first,input bit last,input integer x,input integer y);
      begin
        idle(); qi=1;qf=first;qe=last;dx=x;dy=y;
      end
    endtask
    task verify(input integer ok,input integer fault);
      begin
        repeat(4) idle();
        if(valid!==1 || rc!==ok[0] || sync_error!==fault[0] || data!==(ok?8'hff:8'h00))
          $fatal(1,"guard test=%d v=%b rc=%b data=%h fault=%b",tests,valid,rc,data,sync_error);
        tests=tests+1;
      end
    endtask
    task prime;
      begin row(0,W,1);row(1,W,1);row(2,W,1);idle(); end
    endtask
    integer k,phase;
    initial begin
      repeat(4)idle();rst_n=1;
      // No sensor SOF, negative residual, lower signed endpoint, all-ones output.
      ask(1,0,0,0);verify(0,1);
      prime();ask(1,0,-1,0);verify(0,0);
      ask(0,0,-256,255);verify(1,0);
      ask(0,0,-32768,0);verify(0,0);
      ask(0,0,32767,0);verify(0,0);
      ask(0,0,255,255);verify(1,0);
      // Duplicate request start and early or missing EOL poison the rest.
      ask(1,0,0,0);verify(0,1);
      ask(0,0,0,0);verify(0,1);
      prime();ask(1,1,0,0);verify(0,1);
      prime();ask(0,0,0,0);verify(0,1);
      prime();
      for(k=0;k<W;k=k+1) begin
          ask(k==0,0,0,0);verify(k!=W-1,k==W-1);
      end
      // Short and unterminated lines must not expose old RAM.
      row(0,W,1);row(1,W-1,1);idle();ask(1,0,0,0);verify(0,0);
      if(poisoned!==1) $fatal(1,"short line");
      row(0,W,1);row(1,W,0);idle();ask(1,0,0,0);verify(0,0);
      if(poisoned!==2) $fatal(1,"missing EOL");
      // A sensor SOF must invalidate every in-flight stage.
      for(phase=0;phase<4;phase=phase+1)begin
          prime();ask(1,0,0,0);
          for(k=0;k<4;k=k+1)begin
              if(k==phase)begin si=1;sf=1;se=0;end
              idle();
          end
          if(valid!==1 || rc!==0 || data!==0)$fatal(1,"SOF collision phase %d",phase);
          tests=tests+1;
      end
      // The old first slot aliases row 4 before/at synchronous BRAM read.
      for(phase=0;phase<2;phase=phase+1)begin
          prime();row(3,W,1);ask(1,0,0,0);
          for(k=0;k<4;k=k+1)begin
              if(k==phase)begin si=1;sf=0;se=0;end
              idle();
          end
          if(valid!==1 || rc!==0 || data!==0)$fatal(1,"slot collision phase %d",phase);
          tests=tests+1;
      end
      if(collisions<6) $fatal(1,"missing collision evidence count=%0d",collisions);
      // No new input frame may begin without SOF after y==H-1.
      for(k=0;k<H;k=k+1) row(k,W,1);
      idle();si=1; idle();ask(1,0,0,5*256);verify(0,1);
      prime();ask(1,0,0,0);verify(1,0);
      $display("PASS Q8 guard checks=%0d poison=%0d collision=%0d miss=%0d",tests,poisoned,collisions,missed);
      $finish;
    end
endmodule

