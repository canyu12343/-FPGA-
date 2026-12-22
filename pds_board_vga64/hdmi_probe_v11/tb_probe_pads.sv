// Build with the installed PDS GTP_ODDR_E1.v simulation model.
// Supply the deasserted global reset expected by that model.
module GRS_INST;
    wire GRSNET = 1'b1;
endmodule

module tb_probe_pads;
    reg pix=0;
    reg [26:0] pixels=0;
    reg [26:0] previous=0;
    wire [26:0] pads;
    wire pin;
    integer k;
    probe_pads uut(pix,pixels,pin,pads);
    initial begin
        for (k=0;k<600;k=k+1) begin
            pixels=k<28 ? (27'd1<<k) : $random;
            #4; pix=1;
            #2; if (k>1 && (pin!==0 || pads!==previous))
                $fatal(1,"data launch mismatch %0d %h %h",k,pads,previous);
            #3; pix=0;
            #2; if (k>1 && (pin!==1 || pads!==previous))
                $fatal(1,"rising edge mismatch %0d %h %h",k,pads,previous);
            previous=pixels;
        end
        $display("PASS ODDR clock polarity, 27 pins and both data halves");
        $finish;
    end
endmodule
