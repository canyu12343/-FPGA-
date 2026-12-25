// Independent stalled, interrupted and restart checks for the physical scheduler.
// Pre-edge comparison uses the number of completed rows from the PREVIOUS edge.
module tb_optic_schedule_v10;
    `include "depth_profile.vh"
    reg clk=0,resetn=0,flush=0,wr_valid=0,wr_sof=0,wr_eol=0,ready=0;
    wire good,first,last,busy,admit,window;
    wire [11:0] x,y;
    reg [8:0] bound[0:479];
    reg [11:0] floor_y=0;
    optic_schedule_v10 #(.BUF_ROWS(V9_BUF_ROWS),.LOOKAHEAD_Y(V9_LOOKAHEAD_Y),.LOOKBACK_Y(V9_LOOKBACK_Y)) uut(
        clk,resetn,flush,wr_valid,wr_sof,wr_eol,floor_y,ready,
        good,first,last,x,y,busy,admit,window);
    integer full=0,completed=0,wx=0,rx=0,ry=0,cycles=0,high=0;
    integer fire=0,target=0,guard=0,stall=0,stop=0,mode;
    integer saw_reset=0,stalled_ends=0,blocked=0,allow=0;
    reg [31:0] randstate=32'hc27430a7;
    task cycle;
        begin
            #1;
            randstate={randstate[30:0],randstate[31]^randstate[21]^randstate[1]^randstate[0]};
            stop=0;
            if(mode==0 && ry==139 && rx==639 && !saw_reset)begin
                stop=1;saw_reset=1;
            end
            flush=stop;
            resetn=(cycles>2);
            target=bound[ry];
            if(floor_y>0 && ry+floor_y>target)target=ry+floor_y;
            if(target>479)target=479;
            guard=(ry>V9_LOOKBACK_Y ? ry-V9_LOOKBACK_Y:0)+V9_BUF_ROWS-2;
            if(busy && (window!==(completed<guard)))$fatal(1,"bad overwrite credit");
            if(resetn && admit!==!busy)$fatal(1,"inconsistent SOF admit");
            if(!window)blocked=blocked+1;
            wr_valid=resetn && !flush && window && completed<480 && randstate[8:6]!=0;
            wr_sof=wr_valid && wx==0 && completed==0;
            wr_eol=wr_valid && wx==639;
            if(rx==639 && stall<2)begin
                ready=0;stall=stall+1;stalled_ends=stalled_ends+1;
            end else ready=randstate[3:0]>=4;
            allow=busy && completed>target && resetn && !flush;
            fire=allow && ready;
            #1;clk=1;#1;
            if(!resetn || flush)begin
                if(good || busy || !admit)$fatal(1,"late token after flush");
                wx=0;rx=0;ry=0;completed=0;stall=0;
            end else begin
                if(good!==fire[0])$fatal(1,"incorrect row timing %d %d %d",rx,ry,completed);
                if(good)begin
                    if(x!=rx || y!=ry || first!=(rx==0 && ry==0) || last!=(rx==639))
                        $fatal(1,"bad coordinates");
                    if(completed<=bound[ry])$fatal(1,"read before commit");
                    if(rx==639)begin
                        stall=0;rx=0;
                        if(ry==479)begin
                            if(busy || !admit || completed!=480)$fatal(1,"drain failure");
                            full=full+1;ry=0;completed=0;
                        end else ry=ry+1;
                    end else rx=rx+1;
                end
                if(wr_valid)begin
                    if(wx==639)begin wx=0;completed=completed+1;end
                    else wx=wx+1;
                end
            end
            #1;clk=0;cycles=cycles+1;
            if(cycles>1800000)$fatal(1,"timeout");
        end
    endtask
    initial begin
        $readmemh(V9_SCAN_PATH,bound);
        mode=0;while(full<1)cycle();
        mode=1;floor_y=V9_LOOKAHEAD_Y;while(full<2)cycle();
        if(!saw_reset || blocked<5 || stalled_ends<1920)$fatal(1,"coverage");
        $display("PASS optic_schedule %d ticks %d blocked, %d EOL waits, flush and 2 drains",cycles,blocked,stalled_ends);
        $finish;
    end
endmodule
