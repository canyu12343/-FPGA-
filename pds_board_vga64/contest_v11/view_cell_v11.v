// Local video only. A 2x2 cell may show one of its measured Q6 samples.
// Require three valid, unfilled, ZNCC-supported returns joined by <=1px
// gaps in the sorted sequence. Never feed the selection back to the engine.
module view_cell_v11(
    input wire clk,enable,
    input wire [9:0] x,input wire [8:0] y,
    input wire [7:0] luma,confidence,input wire [15:0] q,
    output wire [8:0] cell_data
);
    localparam [12:0] NA=13'h1fff;
    wire ok=(q>0 && q<16'd6144 && (confidence & 8'h52)==8'h42);
    wire [12:0] cur=ok?q[12:0]:NA;
    reg [12:0] prev;
    reg [7:0] gray;
    wire [8:0] total={1'b0,luma}+{1'b0,gray};
    wire [12:0] lo=prev<cur?prev:cur;
    wire [12:0] hi=prev<cur?cur:prev;

    // Each even input row writes 320 ordered pairs. The next odd row reads
    // one cycle before use. There is no same-address simultaneous access.
    (* syn_ramstyle="block_ram" *) reg [34:0] top_row[0:319];
    reg [34:0] top;
    always @(posedge clk)begin
        if(enable && !x[0])begin prev<=cur;gray<=luma;end
        if(enable && x[0] && !y[0])top_row[x[9:1]]<={total,hi,lo};
        if(enable && !x[0] && y[0])top<=top_row[x[9:1]];
    end
    wire [12:0] a=top[12:0],b=top[25:13];
    wire [12:0] v0=(a<lo)?a:lo;
    wire [12:0] v3=(b<hi)?hi:b;
    wire [12:0] i1=(a<lo)?lo:a;
    wire [12:0] i2=(b<hi)?b:hi;
    wire [12:0] v1=(i1<i2)?i1:i2;
    wire [12:0] v2=(i1<i2)?i2:i1;
    wire keep=(v2!=NA) && ((v2-v1)<=13'd64) &&
              ((v1-v0)<=13'd64 || (v3!=NA && (v3-v2)<=13'd64));
    wire [4:0] level=(v1<13'd1024)?{1'b0,v1[9:6]}:
                     (v1<13'd3072)?(5'd12+{1'b0,v1[11:8]}):(5'd18+{1'b0,v1[12:9]});
    wire [9:0] light={1'b0,top[34:26]}+{1'b0,total};
    wire [13:0] y15={light,4'd0}-{4'd0,light}+14'd512;
    assign cell_data={keep?level+5'd1:5'd0,y15[13:10]};
endmodule
