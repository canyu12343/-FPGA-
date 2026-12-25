// Real SCCB master, dual init, measured HREF timestamps and closed-loop servo.
// No forced outputs. 1 MHz simulated timebase, 24 clocks per line (scaled).
module tb_control_v9 #(parameter FINE=0, RATIO=1);
    localparam T=24;
    reg clk=0,rst=1,corrupt=0;
    always #5 clk=~clk;
    wire [2:0] scl,sda;
    genvar b;
    generate for(b=0;b<3;b=b+1)begin: up
        pullup(scl[b]);pullup(sda[b]);
    end endgenerate
    wire v1,v2,h1,h2,t1,t2,a,bok,done,ae,flip,request,cmd_eye,ready,ack,failed,lock,err;
    wire [15:0] va,vb,la,lb,cmd_value,corrections;
    wire [19:0] ea,eb;
    wire [9:0] ga,gb;
    wire [3:0] flags;
    wire [31:0] line1,line2,id,stale;
    wire signed [15:0] dline;
    wire signed [31:0] delta;
    wire paired,measured;
    integer offset=0;
    sensor_model_v9 #(.CLOCKS(T),.OTHER(0),.VTS_SCALE(RATIO)) l(clk,rst,offset>0 ? offset:0,corrupt,scl[1],sda[1],v1,h1,t1,va,la,ea,ga);
    sensor_model_v9 #(.CLOCKS(T),.OTHER(1),.VTS_SCALE(RATIO)) r(clk,rst,offset<0 ? -offset:0,corrupt,scl[2],sda[2],v2,h2,t2,vb,lb,eb,gb);
    ov5640_dual_init_sync #(.FRAME_SYNC(1),.CLK_FREQ(1000000),.POR_CYCLES(4),.RST_CYCLES(4),.AE_CYCLES(8),.I2C_TIMEOUT(2500))
      init(.clk(clk),.rst(rst),.i2c_scl(scl),.i2c_sda(sda),.vsync1(v1),.vsync2(v2),
           .cam1_ok(a),.cam2_ok(bok),.ae_locked(ae),.flip_verified(flip),.init_done(done),.err_flags(flags),
           .vts_valid(request),.vts_eye(cmd_eye),.vts_value(cmd_value),.vts_ready(ready),
           .vts_done(ack),.vts_failed(failed));
    pair_timestamp_v6 #(.MEASURE_HREF(1),.LINE_CYCLES(T+4),.MAX_SKEW_CYC(480*T))
      ts(.clk(clk),.rst_n(!rst),.cam1_vs_tog_async(t1),.cam2_vs_tog_async(t2),
         .href_left_async(h1),.href_right_async(h2),.line_left(line1),.line_right(line2),.line_valid(measured),
         .pair_valid(paired),.pair_dline(dline),.pair_id(id),.pair_dt_cyc(delta),.stat_stale_drops(stale));
    wire line_ok=measured && line1<=line2+4 && line2<=line1+4;
    generate
        if(FINE)begin: fine
            vts_servo_fine_v9 #(.STALE_CYC(200000)) servo(clk,!rst,done && ae,paired,line_ok,delta,
                line1,line2,request,cmd_eye,cmd_value,ready,ack,failed,lock,err,corrections);
        end else begin: previous
            vts_servo_v7 #(.STALE_CYC(200000)) servo(clk,!rst,done && ae,paired,line_ok,dline,
                request,cmd_eye,cmd_value,ready,ack,failed,lock,err,corrections);
        end
    endgenerate
    integer txn,ok_cnt,seen,prev_abs,ab,acks;
    always @(posedge clk)begin
        if(rst)begin txn=0;ok_cnt=0;seen=0;prev_abs=256*T;acks=0;end
        else begin
            if(init.phase==7 && init.st==init.S_SYNC_LOAD && (init.frames1<2 || init.frames2<2))
                $fatal(1,"early AE readback");
            if(done && !corrupt && {a,bok,ae,flip,flags}!==8'hf0)
                $fatal(1,"init bad %b", {a,bok,ae,flip,flags});
            if(done && (ea!==eb || ga!==gb || ea!==20'h01f40 || ga!==10'h03c))
                $fatal(1,"exposure mismatch %h/%h gain %h/%h",ea,eb,ga,gb);
            if(done && paired)begin
                if(!line_ok || line1!=T || line2!=T || stale)$fatal(1,"timestamps");
                if(!seen && $signed(delta)!=offset)$fatal(1,"first skew %d expected %d",$signed(delta),offset);
                ab=delta[31] ? -$signed(delta):$signed(delta);
                if($signed(dline)!=(delta[31] ? -((ab+T/2)/T):(ab+T/2)/T))$fatal(1,"rounding");
                if(ab>prev_abs)$fatal(1,"diverging skew %d",ab);
                prev_abs=ab;seen=seen+1;
                if(ab*16<=(FINE ? 5*T:24*T))ok_cnt=ok_cnt+1;else ok_cnt=0;
            end
            if(request && ready)begin
                if(cmd_eye!=(offset>0))$fatal(1,"wrong eye");
                if(txn%2==0 && (cmd_value<=984 || cmd_value>992))$fatal(1,"bad nudge %d",cmd_value);
                if(txn%2==1 && cmd_value!=984)$fatal(1,"restore missing");
                txn=txn+1;
            end
            if(ack)acks=acks+1;
            if(lock && (err || !done || !ae || !flip || flags || ok_cnt<4))$fatal(1,"bad lock");
        end
    end
    task automatic run(input integer skew,inject);
        integer limit;
        begin
            @(posedge clk); #1;rst=1;offset=skew;corrupt=0;
            repeat(10)@(posedge clk);#1;rst=0;
            limit=0;
            while(!lock && !err && limit<3300000)begin
                @(negedge clk);
                if(done && inject)corrupt=1;
                limit=limit+1;
            end
            repeat(20)@(posedge clk);
            if(inject)begin
                if(!err || !failed || lock || !flags[3] || ae)$fatal(1,"readback fault not contained");
                $display("PASS injected VTS mismatch flags=%x lock=%d ae=%d",flags,lock,ae);
            end else begin
                if(!lock || err || failed || txn!=2*corrections || txn!=acks || va!=984 || vb!=984 ||
                      la+lb!=2+txn || prev_abs*16>(FINE ? 5*T:24*T))$fatal(1,"servo fail skew=%d flags=%x txn=%d ack=%d",skew,flags,txn,acks);
                $display("PASS servo ticks=%0d final=%0d corrections=%0d pairs=%0d commands=%0d lock_streak=%0d ratio=%0d fine=%0d",skew,$signed(delta),corrections,seen,txn,ok_cnt,RATIO,FINE);
            end
        end
    endtask
    initial begin
        run(11*T+3,0);
        run(-4*T,1);
        if(RATIO==2)run(-2606,0);
        else run(-110*T,0);
        $display("PASS true control path, two delayed SCCB models");
        $finish;
    end
endmodule

