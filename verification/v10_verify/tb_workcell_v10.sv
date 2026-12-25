// The two-stage selector must accept one closed component per cycle.
module tb_workcell_v10;
    reg clk=0,rst_n=0,start=0,closing=0;
    reg [179:0] blob=0;
    reg [19:0] cutoff=0;
    wire [179:0] admitted;
    workcell_v10 dut(clk,rst_n,start,closing,blob,cutoff,admitted);
    reg [202:0] dat[0:8191];
    reg [179:0] expected=0;
    integer i,hits=0;
    task tick;
        begin
            #1;clk=1;#1;
            if(!rst_n || start)expected=0;
            if(admitted!==expected)$fatal(1,"wrong record at %d got %h expected %h",i,admitted,expected);
            if(admitted!=0)hits=hits+1;
            clk=0;#1;
        end
    endtask
    initial begin
        $readmemh("components.hex",dat);
        tick();
        rst_n=1;
        for(i=0;i<8192;i=i+1)begin
            {start,closing,cutoff,blob}=dat[i][201:0];
            tick();
            expected=dat[i][202] ? blob:0;
        end
        closing=0;start=0;
        tick();expected=0;tick();tick();
        if(hits<150)$fatal(1,"insufficient positive controls");
        $display("PASS workcell 8192 records, %0d admitted, resets, adjacent components",hits);
        $finish;
    end
endmodule
