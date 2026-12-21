// Pin-level SCCB. Shadow registers are visible only at the next VSYNC.
// The two slave frame phases differ. No hierarchy forces the controller state.
`timescale 1ns/1ps
module tb_camera_sccb_v10;
    reg clk=0,rst=1;
    always #1 clk=~clk;
    tri1 [2:0] scl,sda;
    reg [2:1] drive=3;
    assign sda[1]=drive[1] ? 1'bz:1'b0;
    assign sda[2]=drive[2] ? 1'bz:1'b0;
    reg [2:1] vs=0;
    reg apply=0,vreq=0,eye=0,freeze=0,bad=0,reject=0;
    reg [15:0] vts=984;
    reg [19:0] ne=0;reg [9:0] ng=0;
    wire [19:0] le;wire [9:0] lg;
    wire ca,cb,locked,done,flip,ready,v_done,v_failed;
    wire [3:0] errs;
    wire [1:0] fb,retries;wire [15:0] addr;wire [7:0] exp,got;
    ov5640_dual_init_sync #(.FRAME_SYNC(1),.CLK_FREQ(1000000),
        .POR_CYCLES(4),.RST_CYCLES(4),.AE_CYCLES(12)) d(
        .clk(clk),.rst(rst),.i2c_scl(scl),.i2c_sda(sda),.cam1_ok(ca),.cam2_ok(cb),
        .ae_locked(locked),.init_done(done),.vsync1(vs[1]),.vsync2(vs[2]),
        .flip_verified(flip),.first_bad_bus(fb),.first_bad_addr(addr),
        .first_expected(exp),.first_actual(got),.retry_count(retries),
        .vts_valid(vreq),.vts_eye(eye),.vts_value(vts),.vts_ready(ready),
        .vts_done(v_done),.vts_failed(v_failed),.err_flags(errs),
        .ev_apply(apply),.ev_e(ne),.ev_g(ng),.locked_e(le),.locked_g(lg));
    reg [7:0] live[1:2][0:9];
    reg [7:0] bufset[1:2][0:9];
    reg busy[1:2],pending[1:2],closed[1:2];
    integer launches[1:2],vs_age[1:2],init_case=0;
    function integer slot(input [15:0] sub);
        case(sub)
        16'h3500:slot=0;16'h3501:slot=1;16'h3502:slot=2;16'h350a:slot=3;
        16'h350b:slot=4;16'h3503:slot=5;16'h3820:slot=6;16'h3821:slot=7;
        16'h380e:slot=8;16'h380f:slot=9;default:slot=-1;
        endcase
    endfunction
    task automatic store_byte(input integer bus,input [15:0] sub,input [7:0] value);
        integer k;
        begin
            k=slot(sub);
            if(sub==16'h3212)begin
                case(value)
                0:begin
                    if(busy[bus] || pending[bus])$fatal(1,"overlap %d",bus);
                    busy[bus]=1;closed[bus]=0;
                    for(k=0;k<10;k=k+1)bufset[bus][k]=live[bus][k];
                end
                8'h10:begin
                    if(!busy[bus])$fatal(1,"bad end");
                    busy[bus]=0;closed[bus]=1;
                end
                8'ha0:begin
                    if(!closed[bus])$fatal(1,"bad launch");
                    pending[bus]=1;closed[bus]=0;launches[bus]=launches[bus]+1;
                    vs_age[bus]=0;
                end
                default:$fatal(1,"unexpected group");
                endcase
            end else if(k>=0)begin
                if(busy[bus])bufset[bus][k]=value;
                else live[bus][k]=value;
            end
        end
    endtask
    task automatic slave(input integer bus);
        reg [7:0] rx,tx;reg [15:0] sub;integer count,pos,rd,k;
        reg lc,ld,c,a;
        begin
            sub=0;pos=0;rd=0;count=0;rx=0;lc=1;ld=1;
            forever begin
                @(posedge clk);
                c=scl[bus];a=sda[bus];
                if(rst)begin drive[bus]=1;count=0;pos=0;end
                else if(lc && c && ld && !a)begin count=0;pos=0;drive[bus]=1;end
                else if(lc && c && !ld && a)drive[bus]=1;
                else if(!lc && c)begin
                    if(count<8 && !(rd && pos==1))rx={rx[6:0],a};
                    count=count+1;
                end else if(lc && !c)begin
                    if(count==8)begin
                        if(pos==0)begin rd=rx[0];drive[bus]=reject && bus==2;end
                        else if(rd && pos==1)drive[bus]=1;
                        else begin
                            if(pos==1)sub[15:8]=rx;
                            else if(pos==2)sub[7:0]=rx;
                            else if(pos==3)store_byte(bus,sub,rx);
                            drive[bus]=0;
                        end
                    end else if(count==9)begin
                        count=0;pos=pos+1;
                        if(rd && pos==1)begin
                            k=slot(sub);
                            if(sub==16'h300a)tx=8'h56;
                            else if(sub==16'h300b)tx=8'h40;
                            else if(k>=0)begin
                                tx=live[bus][k];
                                if(k==4 && bus==2 && bad)tx=tx^1;
                                if(k<6 && launches[bus]>0 && vs_age[bus]<2 && !reject)
                                    $fatal(1,"early exposure readback");
                            end else tx=0;
                            drive[bus]=tx[7];
                        end else drive[bus]=1;
                    end else if(rd && pos==1 && count<8)drive[bus]=tx[7-count];
                end
                lc=c;ld=a;
            end
        end
    endtask
    integer phase=0;
    always @(negedge clk)begin
        phase=(phase+1)%6001;
        vs[1]=(phase<40);vs[2]=(phase>=1000 && phase<1040 && !freeze);
    end
    task automatic vsedge(input integer b);
        integer j;
        begin
            vs_age[b]=vs_age[b]+1;
            if(pending[b])begin
                for(j=0;j<10;j=j+1)live[b][j]=bufset[b][j];
                pending[b]=0;
            end
        end
    endtask
    always @(posedge vs[1])vsedge(1);
    always @(posedge vs[2])vsedge(2);
    initial slave(1);
    initial slave(2);
    task start;
        integer i,j;
        begin
            rst=1;vreq=0;apply=0;bad=0;freeze=0;reject=0;
            repeat(4)@(negedge clk);
            for(i=1;i<=2;i=i+1)begin
                for(j=0;j<10;j=j+1)live[i][j]=0;
                live[i][0]=8'h01;live[i][1]=8'h5a;live[i][2]=8'h80;
                live[i][4]=8'hfe;
                pending[i]=0;closed[i]=0;busy[i]=0;launches[i]=0;vs_age[i]=0;
            end
            rst=0;wait(done);@(negedge clk);
            if({ca,cb,locked,flip,ready,errs}!==9'h1f0 || le!==15680 || lg!==248)
                $fatal(1,"initial clamp/verify e=%h g=%h err=%b addr=%h %h vs %h",le,lg,errs,addr,got,exp);
        end
    endtask
    task issue(input [19:0] e,input [9:0] g);
        begin
            ne=e;ng=g;apply=1;@(negedge clk);apply=0;
        end
    endtask
    integer i;
    initial begin
        start();
        issue(16000,30);issue(21,0);
        if(!locked || le!=15680 || lg!=248)$fatal(1,"bad codes entered");
        eye=1;vts=990;vreq=1;issue(4000,48);vreq=0;
        wait(v_done);@(negedge clk);
        if(!locked || v_failed || le!=15680 || {live[2][8],live[2][9]}!==16'd990)$fatal(1,"servo priority");
        vts=984;vreq=1;@(negedge clk);vreq=0;wait(v_done);@(negedge clk);
        if(v_failed || !ready || {live[2][8],live[2][9]}!==16'd984)$fatal(1,"restore");
        issue(4125,63);
        if(locked || flip || ready)$fatal(1,"allow during update");
        wait(ready || errs);@(negedge clk);
        if(!locked || !flip || errs || le!==4125 || lg!==63)$fatal(1,"update");
        for(i=1;i<=2;i=i+1)begin
            if({live[i][0],live[i][1],live[i][2]}!==24'd4125 ||
               {live[i][3],live[i][4]}!==16'd63 || live[i][5]!==3)$fatal(1,"lost eye");
        end
        bad=1;issue(5000,16);
        wait(d.st==d.S_DONE);@(negedge clk);
        if(retries!==2 || locked || !errs[3] || ready || fb!=2 || addr!=16'h350b)$fatal(1,"mismatch");
        $display("PASS SCCB shadow, dual edges, relock, VTS priority, retries");
        start();freeze=1;issue(5000,64);
        wait(d.st==d.S_DONE);@(negedge clk);
        if(locked || !errs[2] || ready)$fatal(1,"missing second VSYNC");
        $display("PASS missing VSYNC");
        start();reject=1;issue(3600,32);
        wait(d.st==d.S_DONE);@(negedge clk);
        if(locked || !errs[1] || ready || cb)$fatal(1,"NACK isolation");
        $display("PASS NACK, no partial exposure is valid");
        $finish;
    end
    initial begin #6000000;$fatal(1,"SCCB test timeout");end
endmodule
