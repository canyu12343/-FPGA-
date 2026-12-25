// Active control word from the E94 OV5640 initializer, measured at the bus.
// The digital propagation model deliberately stresses opposite edge delays.
`timescale 1ns/1ps
module tb_sccb_io #(
    parameter integer RISE_NS=0,
    parameter integer FALL_NS=0,
    parameter integer DATA_RISE=RISE_NS,
    parameter integer DATA_FALL=FALL_NS,
    parameter integer VALID_NS=900,
    parameter integer BUS=1
);
    reg clk=0,rst=1,req=0,sel=0;
    reg [4:0] idx=0;
    reg [31:0] wd=0;
    wire [31:0] val;
    tri1 [2:0] scl,sda;
    reg pull=0;
    assign sda[BUS]=pull?1'b0:1'bz;
    wire #(RISE_NS,FALL_NS) c=scl[BUS];
    wire #(DATA_RISE,DATA_FALL) d=sda[BUS];
    // Use a half period rounded down by 0.519 ps.
    always #18.518 clk=!clk;
    i2c_master #(.CLK_FREQ(27000000)) dut(clk,rst,req,sel,idx,wd,val,scl,sda);
    integer active=0,starts=0,stops=0,edges=0,reads=0,repeats=0;
    realtime high,low,begin_tx,end_tx,data_t;
    realtime min_hi=1.0e9,min_lo=1.0e9,min_start=1.0e9,min_stop=1.0e9;
    realtime min_buf=1.0e9,min_repeat=1.0e9,min_setup=1.0e9;
    always @(negedge d) if(!rst && c===1'b1) begin
        if(active) begin
            repeats=repeats+1;
            if($realtime-high<min_repeat)min_repeat=$realtime-high;
            if($realtime-high<600.0)$fatal(1,"Sr setup");
        end else if(stops!=0) begin
            if($realtime-end_tx<min_buf)min_buf=$realtime-end_tx;
            if($realtime-end_tx<1300.0)$fatal(1,"tBUF");
        end
        starts=starts+1;
        active=1;
        begin_tx=$realtime;
    end
    always @(posedge d) if(!rst && c===1'b1) begin
        if(!active)$fatal(1,"stray stop");
        stops=stops+1;
        active=0;
        end_tx=$realtime;
        if($realtime-high<min_stop)min_stop=$realtime-high;
        if($realtime-high<600.0)$fatal(1,"stop setup");
    end
    always @(d) if(!rst) data_t=$realtime;
    always @(negedge c) if(!rst) begin
        if(!active)$fatal(1,"clock outside transaction");
        if(begin_tx>high) begin
            if($realtime-begin_tx<min_start)min_start=$realtime-begin_tx;
            if($realtime-begin_tx<600.0)$fatal(1,"start hold");
        end else begin
            if($realtime-high<min_hi)min_hi=$realtime-high;
            if($realtime-high<600.0)$fatal(1,"high time");
        end
        low=$realtime;
    end
    always @(posedge c) if(!rst) begin
        edges=edges+1;
        if($realtime-low<min_lo)min_lo=$realtime-low;
        if($realtime-low<1300.0)$fatal(1,"low time");
        if($realtime-data_t<min_setup)min_setup=$realtime-data_t;
        if($realtime-data_t<100.0)$fatal(1,"data setup");
        high=$realtime;
    end

    task automatic wr(input [4:0] a,input [31:0] v);
        begin
            @(negedge clk);req=1;sel=1;idx=a;wd=v;
            @(negedge clk);req=0;sel=0;
        end
    endtask
    task automatic addr(input [7:0] expected,input integer ack);
        integer i;
        begin
            for(i=7;i>=0;i=i-1) begin
                @(posedge c);
                if(d!==expected[i])$fatal(1,"master bit %02x / %d",expected,i);
            end
            @(negedge c);#(VALID_NS);pull=ack;
            @(negedge c);#(VALID_NS);pull=0;
        end
    endtask
    task automatic send(input [7:0] data);
        integer i;
        begin
            // Entry already delayed one tAA by addr.
            for(i=7;i>=0;i=i-1) begin
                pull=!data[i];
                @(negedge c);#(VALID_NS);
            end
            pull=0;
            @(posedge c);
            if(!d)$fatal(1,"expected final master NACK");
            reads=reads+1;
        end
    endtask
    task automatic xfer(input integer mode,input [15:0] regno,input [7:0] data);
        integer rd;
        begin
            rd=(mode==1);
            wr(1,6);wr(2,'h78);wr(3,regno);wr(4,data);
            wr(0,'h41|(BUS<<3)|(rd<<1));
            @(negedge d);@(negedge c);
            addr('h78,mode!=2);
            if(mode!=2) begin
                addr(regno[15:8],1);addr(regno[7:0],1);
                if(rd) begin
                    // The subaddress ACK must be followed by a repeated start.
                    @(posedge c);@(negedge d);@(negedge c);
                    addr('h79,1);send(data);
                end else addr(data,1);
            end
            @(posedge d);
            @(negedge clk);idx=1;sel=0;req=1;
            @(negedge clk);
            while(val[0]===1)@(negedge clk);
            if(val[2:0]!==((mode==2)?3'b110:3'b010))$fatal(1,"completion %08x",val);
            if(rd) begin
                idx=5;@(negedge clk);
                if(val[7:0]!==data)$fatal(1,"readback expected %02x got %08x",data,val);
            end
            req=0;
        end
    endtask
    initial begin
        high=0.0;data_t=0.0;
        #2200;@(negedge clk);rst=0;
        xfer(0,'h3212,'ha0);
        xfer(1,'h3501,'ha5);
        xfer(1,'h350b,'h5a);
        xfer(2,'h300a,'h0);
        xfer(0,'h380f,'he2);
        if(active||starts!=7||repeats!=2||stops!=5||reads!=2||edges!=178)
            $fatal(1,"start=%d repeat=%d stop=%d edges=%d",starts,repeats,stops,edges);
        $display("PASS %d %d %d %d %.3f %.3f %.3f %.3f %.3f %.3f %.3f",BUS,RISE_NS,FALL_NS,VALID_NS,
            min_lo,min_hi,min_start,min_stop,min_buf,min_repeat,min_setup);
        $finish;
    end
    initial #4000000 $fatal(1,"bus timeout");
endmodule
