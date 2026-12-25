module tb_probe_pattern #(parameter FULL=0, FRAMES=16);
    localparam W=FULL ? 1920 : 1280, H=FULL ? 1080 : 720;
    localparam N=FULL ? 2200 : 1650, M=FULL ? 1125 : 750;
    localparam FP=FULL ? 88 : 110, SW=FULL ? 44 : 40, VP=FULL ? 4 : 5;
    reg pix=0,rst=1;
    always #1 pix=~pix;
    wire de,hs,vs,flip;
    wire [23:0] rgb;
    probe_pattern #(.FULL(FULL)) uut(pix,rst,rgb,de,hs,vs,flip);
    integer x,y,f,k,events=0;
    reg [23:0] expected;
    reg last=0;
    initial begin
        repeat (6) @(negedge pix);
        rst=0;
        @(negedge pix);
        for (f=0; f<FRAMES; f=f+1) begin
            for (y=0; y<M; y=y+1)
                for (x=0; x<N; x=x+1) begin
                    @(negedge pix);
                    if (flip!==last) events=events+1;
                    last=flip;
                    if (de!==(x<W && y<H) || hs!==(x>=W+FP && x<W+FP+SW) ||
                        vs!==(y>=H+VP && y<H+VP+5)) $fatal(1,"timing %d %d %d",f,x,y);
                    // Check every blank pixel, edges and a sampling of each stripe.
                    if (!de && rgb!==24'h0) $fatal(1,"lit blanking");
                    if (de && (x==0 || x==W-1 || y==0 || y==H-1) && rgb!==24'hffffff)
                        $fatal(1,"missing white surround");
                    if (de && (y==100 || y==H-25) && x>=4 && x<W-4) begin
                        k=x/(W/8);
                        case(k)
                            0: expected=24'hffffff;
                            1: expected=24'h00ffff;
                            2: expected=24'hff00ff;
                            3: expected=24'h0000ff;
                            4: expected=24'hffff00;
                            5: expected=24'h00ff00;
                            6: expected=24'hff0000;
                            7: expected=24'h000000;
                        endcase
                        if (y==H-25) expected=(k==(f/15)%8) ? 24'hffffff : 24'h182336;
                        if (rgb!==expected) $fatal(1,"colour at %d %d in %d",x,y,f);
                    end
                end
            if (events!=f+1) $fatal(1,"raster count");
        end
        $display("PASS raster %0dx%0d scans=%0d pixels=%0d",W,H,events,N*M*FRAMES);
        $finish;
    end
endmodule
