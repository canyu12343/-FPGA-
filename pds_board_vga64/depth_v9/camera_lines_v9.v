// DVP RGB565 to 8-bit luminance. Ring of independent committed lines.
// One cumulative frame count per eye (counts VSYNC rising edges from reset).
// A good end marker is published only at the following VSYNC. Lost or
// malformed input cannot manufacture the final descriptor for a host frame.
module camera_lines_v9 #(parameter W=640,H=480,AW=4)(
    input pclk,reset,vsync,href,input [7:0] din,
    output reg vs_toggle,overflow,
    input clk,rst,retire,input [9:0] rd,
    output wire available,output wire [31:0] sequence_id,
    output wire [9:0] row,output wire ending,bad,
    output reg [7:0] luma
);
    localparam LINES=1<<AW;
    (* syn_ramstyle="block_ram" *) reg [7:0] mem[0:LINES*1024-1];
    (* syn_ramstyle="block_ram" *) reg [43:0] desc[0:LINES-1];
    (* ASYNC_REG="TRUE" *) reg [AW:0] rs1,rs2,ws1,ws2;
    reg [AW:0] wp,wg,rp,rg;
    wire full=wg=={~rs2[AW:AW-1],rs2[AW-2:0]};
    wire empty=rg==ws2;
    wire [AW:0] wn=wp+1'b1,rn=rp+1'b1;
    wire [AW-1:0] wslot=wp[AW-1:0],rslot=rp[AW-1:0];
    reg [31:0] count;
    reg [10:0] x,y;
    reg [7:0] hi;
    reg v1,h1,half,seen,poison,notified;
    wire [7:0] r={hi[7:3],hi[7:5]},g={hi[2:0],din[7:5],hi[2:1]},b={din[4:0],din[4:2]};
    wire [9:0] light={2'b0,r}+{1'b0,g,1'b0}+{2'b0,b};
    wire frame=vsync && !v1;
    wire close_line=h1 && !href && !vsync && seen;
    wire finish=frame && seen;
    wire good=!poison && !half && x==W && y<H;
    // A bad row can precede the next VSYNC by hundreds of rows. Publish a
    // tombstone as soon as a slot frees so the peer FIFO is drained in time.
    wire early_bad=seen && !notified && !frame &&
                   (poison || (close_line && !good));
    wire push=!reset && !full && !notified && (finish || close_line || early_bad);
    always @(posedge pclk) begin
        if(!reset && !vsync && href && seen && !poison && !full && y<H && half && x<W)
            mem[{wslot,x[9:0]}]<=light[9:2];
        if(push) desc[wslot]<={count,y[9:0],finish || early_bad,
                         early_bad || (finish && (poison || y!=H || h1 || href || half))};
    end
    always @(posedge pclk or posedge reset) begin
        if(reset) begin
            wp<=0;wg<=0;rs1<=0;rs2<=0;count<=0;
            v1<=0;h1<=0;x<=0;y<=0;hi<=0;
            half<=0;seen<=0;poison<=0;notified<=0;vs_toggle<=0;overflow<=0;
        end else begin
            v1<=vsync;h1<=href;rs1<=rg;rs2<=rs1;
            if(push) begin wp<=wn;wg<=wn^(wn>>1);if(early_bad)notified<=1;end
            if(frame) begin
                count<=count+1'b1;vs_toggle<=~vs_toggle;
                if(seen && full) overflow<=1;
                seen<=1;poison<=href;half<=0;x<=0;y<=0;notified<=0;
            end else if(seen) begin
                if(vsync) begin
                    if(href) poison<=1;
                end else if(href) begin
                    if(full) begin poison<=1;overflow<=1;end
                    if(y>=H || x>=W) poison<=1;
                    if(!half) hi<=din;
                    else if(x<=W)x<=x+1'b1;
                    half<=~half;
                end else if(h1) begin
                    if(!good || full) poison<=1;
                    if(full) overflow<=1;
                    if(y<=H)y<=y+1'b1;
                    half<=0;x<=0;
                end
            end
        end
    end
    reg [43:0] tag;
    reg primed;
    always @(posedge clk) begin
        tag<=desc[rslot];
        luma<=mem[{rslot,rd}];
    end
    assign {sequence_id,row,ending,bad}=tag;
    assign available=!empty && primed;
    always @(posedge clk) begin
        if(rst) begin rp<=0;rg<=0;ws1<=0;ws2<=0;primed<=0;end
        else begin
            ws1<=wg;ws2<=ws1;
            primed<=!empty && !retire;
            if(retire && available) begin rp<=rn;rg<=rn^(rn>>1);end
        end
    end
endmodule
