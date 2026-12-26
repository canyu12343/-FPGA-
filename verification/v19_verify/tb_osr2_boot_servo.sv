// Digital VTS response under the existing measured-mode assumption.
// Each VTS step changes one sensor's phase by half an HREF. The actual
// delay between 3008 writes is an INPUT, not a presumed physical skew.
`timescale 1ns/1ps
module tb_osr2_boot_servo;
    reg clk=0,rst_n=0,valid=0,line_ok=1,ack=0,failed=0;
    reg signed [31:0] delta;
    reg [31:0] left,right;
    wire cmd,eye,locked,fault;
    wire [15:0] value,corrections;
    integer wake,sets=0,maximum=0;
    always #1 clk=~clk;
    vts_servo_fine_v9 u(
        .clk(clk),.rst_n(rst_n),.enable(1'b1),.pair_valid(valid),.line_ok(line_ok),
        .dt(delta),.line_left(left),.line_right(right),.cmd_valid(cmd),.cmd_eye(eye),
        .cmd_value(value),.cmd_ready(1'b1),.cmd_done(ack),.cmd_failed(failed),
        .locked(locked),.fault(fault),.corrections(corrections));

    function automatic integer mag(input integer v);
        mag = v<0 ? -v:v;
    endfunction
    task automatic reset_case(input integer skew);
        begin
            rst_n=0;valid=0;ack=0;failed=0;delta=skew;line_ok=1;
            repeat(3)@(negedge clk);
            rst_n=1;
        end
    endtask
    task automatic service(input integer close);
        integer i,j,amount,cmds,dir;
        begin
            valid=1;@(negedge clk);valid=0;cmds=0;
            for(i=0;i<36;i=i+1)begin
                if(cmd)begin
                    if(locked || fault)$fatal(1,"correction while locked or failed");
                    cmds=cmds+1;
                    if(cmds==1)begin
                        dir=eye;amount=value-984;
                        if((eye!==(delta>0)) || amount<1 || amount>8)
                            $fatal(1,"unsafe VTS step, skew=%0d value=%0d",delta,value);
                        j=(amount*(left+right)+2)/4;
                        delta=delta+(eye ? -j:j);
                    end else if(cmds==2)begin
                        if(eye!=dir || value!=984)$fatal(1,"missing restore");
                    end else $fatal(1,"duplicate command");
                    @(negedge clk);
                    if(close)failed=1;else ack=1;
                    @(negedge clk);ack=0;
                end else @(negedge clk);
            end
            if(!close && (cmds==1 || fault))$fatal(1,"command not acknowledged");
        end
    endtask
    task automatic trial(input integer skew);
        integer n;
        begin
            reset_case(skew);
            for(n=0;n<208 && !locked;n=n+1)service(0);
            if(!locked || fault || 32*mag(delta)>5*(left+right) || n<4)
                $fatal(1,"no valid lock %0d %0d",skew,delta);
            if(corrections>maximum)maximum=corrections;
            if(mag(skew)==wake)begin
                if(corrections!=2)$fatal(1,"wrong correction count");
                $display("WAKE %0d %0d %0d %0d %0d %0d",left,right,skew,delta,corrections,n);
            end
            line_ok=0;@(negedge clk);
            if(locked)$fatal(1,"line valid lost");
            sets=sets+1;
        end
    endtask
    integer a,b,k;
    initial begin
        if(!$value$plusargs("WAKE=%d",wake) || wake<=0)$fatal(1,"missing measured command spacing");
        for(a=1305;a<=1306;a=a+1)for(b=1305;b<=1306;b=b+1)begin
            left=a;right=b;
            trial(0);trial(1);trial(-1);
            for(k=-1;k<=1;k=k+2)begin
                trial(k*wake);trial(k*(wake-326));trial(k*(wake+326));
                trial(k*321256);trial(k*407);trial(k*408);trial(k*409);
                trial(k*570);trial(k*571);trial(k*572);
            end
        end
        reset_case(-wake);service(1);
        if(!fault || locked || cmd)$fatal(1,"missing command-failure latch");
        failed=0;repeat(3)begin
            valid=1;@(negedge clk);valid=0;repeat(18)@(negedge clk);
        end
        if(!fault || locked)$fatal(1,"fault not retained");
        $display("PASS SETS %0d MAX_CORR %0d",sets,maximum);
        $finish;
    end
    initial begin #2000000;$fatal(1,"timeout");end
endmodule
