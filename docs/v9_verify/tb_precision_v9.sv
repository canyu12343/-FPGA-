// 27 MHz tick units. The driver uses the range of HREF samples recorded
// on the original VGA board. Delays, backpressure and failures are injected.
module tb_precision_v9;
    reg clk=0,rst_n=0,enabled=1,pair=0,good=1,ready=0,done=0,failed=0;
    reg signed [31:0] dt;
    reg [31:0] l=1828,r=1828;
    wire cmd,eye,locked,fault;
    wire [15:0] value,count;
    always #5 clk=~clk;
    vts_servo_fine_v9 #(.COMMAND_CYC(100),.STALE_CYC(200)) dut(
       clk,rst_n,enabled,pair,good,dt,l,r,cmd,eye,value,ready,done,failed,locked,fault,count);
    task automatic restart;
      begin
        rst_n=0;ready=0;done=0;failed=0;pair=0;dt=0;good=1;enabled=1;l=1828;r=1828;
        repeat(3)@(negedge clk);rst_n=1;repeat(2)@(negedge clk);
        if(cmd || locked || fault || count!=0)$fatal(1,"reset");
      end
    endtask
    task automatic sample(input integer skew);
      begin
        dt=skew;pair=1;@(negedge clk);pair=0;repeat(14)@(negedge clk);
      end
    endtask
    task automatic check_cmd(input integer want,input integer which);
      begin
        repeat(3)begin
          if(!cmd || eye!==which[0] || value!==want[15:0] || locked || fault)$fatal(1,"bad command got %d/%d for %d",eye,value,dt);
          @(negedge clk);
        end
        ready=1;@(negedge clk);ready=0;
        if(cmd)$fatal(1,"command repeated");
        repeat(2)@(negedge clk);
        done=1;@(negedge clk);done=0;
      end
    endtask
    integer i,n,events;
    initial begin
        events=0;
        // Signed residuals across 0.3125 H, rounding half steps, saturation.
        for(i=-16000;i<=16000;i=i+13)begin
            restart();
            sample(i);
            n=((i<0?-i:i)*4+1828)/3656;
            if(i>=-571 && i<=571)begin
              if(cmd || locked || fault)$fatal(1,"band test");
            end else begin
              if(n>8)n=8;
              check_cmd(984+n,i>0);check_cmd(984,i>0);
              if(count!=1)$fatal(1,"bad count");
              events=events+1;
            end
        end
        $display("PASS sweep trials=2462 verified_transactions=%0d",events*2);
        restart();
        sample(-198474);check_cmd(992,0);check_cmd(984,0);
        sample(-191161);sample(-191161);
        sample(-1933);check_cmd(986,0);check_cmd(984,0);
        if(count!=2)$fatal(1,"corrections");
        sample(-105);sample(-105);
        repeat(3)begin sample(-105);if(locked)$fatal(1,"early lock");end
        sample(-105);if(!locked)$fatal(1,"expected lock");
        sample(700);if(!locked || cmd)$fatal(1,"hysteresis");
        sample(801);if(locked)$fatal(1,"out of band");
        check_cmd(985,1);check_cmd(984,1);
        $display("PASS measured phase samples, signed correction and 4-pair hysteresis");
        restart();repeat(4)sample(0);
        if(!locked)$fatal(1,"zero lock");
        repeat(205)@(negedge clk);if(locked || fault)$fatal(1,"stale lock");
        repeat(4)sample(-429);if(!locked)$fatal(1,"lost reacquisition");
        good=0;@(negedge clk);if(locked)$fatal(1,"bad HREF");
        restart();sample(2200);repeat(103)@(negedge clk);
        if(!fault || locked || cmd)$fatal(1,"no ready");
        restart();sample(2200);ready=1;@(negedge clk);ready=0;repeat(103)@(negedge clk);
        if(!fault || locked || cmd)$fatal(1,"no done");
        restart();sample(-1934);check_cmd(986,0);enabled=0;@(negedge clk);
        if(!fault || locked || cmd)$fatal(1,"lost enable during restore");
        restart();sample(-1934);failed=1;@(negedge clk);failed=0;
        if(!fault || locked || cmd)$fatal(1,"command failed");
        restart();sample(-2147483647);if(cmd || locked)$fatal(1,"invalid magnitude");
        $display("PASS stale, re-lock, bad HREF, both timeouts, restoration abort and readback failure");
        $finish;
    end
endmodule

