// Simulation only. Test the assembled panel path with analytic luma and Q6
// stimuli. This fixture has no path to a board or a bitstream.
`timescale 1ps/1ps

module GRS_INST;
    wire GRSNET = 1'b1;
endmodule

module hdmi_panel_scan;
    reg clk=0, pix=0, rst=1, prst=1;
    always #18518 clk=~clk;
    always #6734 pix=~pix;
    reg launch=0, commit=0, valid=0;
    reg [7:0] luma=0;
    reg [15:0] disparity=0;
    wire [26:0] internal, pins;
    wire [31:0] published, skipped;
    wire pin_clock, live;
    contest_view_v11 dut(clk,rst,launch,commit,1'b0,valid,luma,disparity,
        8'h42,176'd0,published,skipped,pix,prst,1'b0,
        internal[26:3],internal[2],internal[1],internal[0],live);
    probe_pads pads(pix,internal,pin_clock,pins);

    // Every 2x2 input cell has an exact expected nibble and disparity
    // colour. Alternate at all row/column boundaries, including the wrap.
    integer u,v;
    initial begin
        repeat(12) @(negedge clk);
        rst=0;
        @(negedge pix); prst=0;
        @(negedge clk); launch=1;
        @(negedge clk); launch=0; valid=1;
        for (v=0;v<480;v=v+1)
            for (u=0;u<640;u=u+1) begin
                luma={2{u[4:1]^v[4:1]}};
                disparity=(u[1]^v[1]) ? 16'd768 : 16'd256;
                @(negedge clk);
            end
        valid=0; commit=1;
        @(negedge clk); commit=0;
        if (published!==1 || skipped!==0) $fatal(1,"bad input publish");
    end

    initial begin
        repeat(2550000) @(posedge pix);
        $fatal(1,"no complete live raster");
    end

    reg [26:0] sample;
    reg [23:0] expected;
    reg [3:0] tone;
    integer x,y,count,overlay;
    initial begin
        wait(live===1);
        count=0; overlay=0;
        while (count<1650*750) begin
            @(posedge pix); #1000;
            if (pin_clock!==0) $fatal(1,"bad launch edge");
            sample=pins;
            @(negedge pix); #1000;
            if (pin_clock!==1 || sample!==pins) $fatal(1,"bad sample edge");
            if (count>0 || pins[2]===1) begin
                x=count%1650; y=count/1650;
                if (pins[2:0]!=={(x<1280 && y<720),(1390<=x && x<1430),(725<=y && y<730)})
                    $fatal(1,"sync %d,%d %b",x,y,pins[2:0]);
                if (^pins===1'bx) $fatal(1,"unknown pin %d,%d",x,y);
                if (!pins[2] && pins[26:3]!==0) $fatal(1,"not blanked");
                if (pins[2] && y>=120 && y<600) begin
                    tone=(x>>1)^((y-120)>>1);
                    expected=x<640 ? {6{tone}} :
                        (tone[0] ? 24'h00ff6d : 24'h0092ff);
                    if (pins[26:3]!==expected)
                        $fatal(1,"at %d,%d got %h expected %h",x,y,pins[26:3],expected);
                end else if (pins[2] && pins[26:3]!==24'h0b1622)
                    overlay=overlay+1;
                count=count+1;
            end
        end
        if (overlay<25000 || !live || published!==1 || skipped!==0)
            $fatal(1,"bad HUD or mailbox state");
        $display("PASS panel pin raster %0d ticks 614400 central samples HUD %0d",count,overlay);
        $finish;
    end
endmodule
