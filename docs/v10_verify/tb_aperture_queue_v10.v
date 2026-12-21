// Stress pass-through, queue wrap, head bypass, reset with queued samples,
// and all flush lengths up to and including 3*1280+3 clocks.
module tb_aperture_queue_v10;
    parameter L=34,I=1;
    reg clk=0,reset=0,flush=0,v=0;
    reg [19:0] data=0;
    wire valid,failed;
    wire [19:0] result;
    aperture_queue_v10 #(.LAG(L),.INTERVAL(I),.WIDTH(20)) dut(
        .clk(clk),.rst_n(reset),.flushing(flush),.s_valid(v),.s_data(data),
        .m_valid(valid),.m_data(result),.fault(failed));
    integer received=0,sent=0,available=0,prev=0,now=0;
    integer peak=0,words=0,clocked=0,seed=48311;
    always #3 clk=~clk;
    task push(input integer run,input integer stop,input integer feed);
        integer fire;
        begin
            reset=run;flush=stop;v=feed;
            data=((sent+12345)*7117) & 20'hfffff;
            #1;
            if(!run) begin
                sent=0; received=0; available=0; prev=0;
            end else begin
                if(feed) begin available=available+1;sent=sent+1; end
                fire=(available>0)&&!stop&&((I==1)||!prev);
                if(valid!==fire[0] || failed!==1'b0) $fatal(1,"handshake %d",clocked);
                if(fire) begin
                    if(result!==(((received+12345)*7117)&20'hfffff)) $fatal(1,"pixel %d",received);
                    available=available-1;
                    received=received+1;
                    words=words+1;
                end
                if(available>peak)peak=available;
                prev=fire;
            end
            @(posedge clk); @(negedge clk); clocked=clocked+1;
        end
    endtask
    integer k,j,n,gap;
    initial begin
        push(0,0,0);
        for(k=0;k<(L<200 ? L+1 : 10);k=k+1)begin
            n=L<200 ? k : ((k==0)?0:(k==1)?1:(k==2)?L-1:(k==3)?L:($urandom(seed)%L));
            for(j=0;j<n*I;j=j+1)push(1,1,(j%I)==0);
            if(available!=n)$fatal(1,"queue depth");
            for(j=0;j<2*L*I;j=j+1)push(1,0,(j%I)==0);
            gap=0;
            for(j=0;j<L*I;j=j+1) begin
                if(gap==0)begin
                    gap=I+($urandom(seed)%3);
                    push(1,0,1);
                end else push(1,0,0);
                gap=gap-1;
            end
            for(j=0;j<(L+3)*I;j=j+1)push(1,0,0);
            if(available || valid || failed)$fatal(1,"drain");
        end
        for(j=0;j<L*I;j=j+1)push(1,1,(j%I)==0);
        push(0,0,0);
        for(j=0;j<2*L*I;j=j+1)push(1,0,(j%I)==0);
        push(1,0,0);
        if(peak!=L || available!=0 || failed)$fatal(1,"unreached peak");
        $display("OK interval=%0d peak=%0d words=%0d clocks=%0d",I,peak,words,clocked);
        $finish;
    end
endmodule

