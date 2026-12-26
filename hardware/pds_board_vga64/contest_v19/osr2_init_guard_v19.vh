// Guard42 companion for the existing OV5640 sequencer.  The staging tool
// inlines this block after the local signal declarations, leaving the old
// implementation intact. Never select the PLL before its dividers verify.
// U27 is shared by J4 and J5, nominally 24 MHz, independent of clk_27m.
localparam [3:0] VERIFY_ROM=9, WAKE_WRITE=10, WAKE_CHECK=11, PAD_CHECK=12, PLL_CHECK=13;
function [7:0] startup_mask;
    input [15:0] addr;
    begin
        case(addr)
            16'h3008:startup_mask=8'hc0; // reset cleared, software power down
            16'h3034:startup_mask=8'h0f;
            16'h3035:startup_mask=8'hff;
            16'h3036:startup_mask=8'hff;
            16'h3037:startup_mask=8'h1f;
            16'h3039:startup_mask=8'h80;
            16'h3103:startup_mask=8'h02;
            16'h3108:startup_mask=8'h3f;
            default:startup_mask=0;
        endcase
    end
endfunction
wire [7:0] boot_mask=startup_mask(xfer_sub);
wire boot_read=phase==VERIFY_ROM || phase==WAKE_CHECK || phase==PAD_CHECK || phase==PLL_CHECK;
wire boot_cycle=phase<=2 || phase>=VERIFY_ROM;
wire verify_after_write=phase==2 && rom_addr>=2 && (|boot_mask);
wire id_error=phase==1 && (id_hi!=8'h56 || id_lo!=8'h40);
reg boot_mismatch;
always @(posedge clk) begin
    if (rst) boot_mismatch<=0;
    else if (st==S_RD_CAP && boot_read && (boot_mask==0 || ((rsp_rdata[7:0]^xfer_wdat)&boot_mask)!=0))
        boot_mismatch<=1;
end
wire startup_rejected=boot_cycle && (last_nack || last_to || id_error || boot_mismatch);
