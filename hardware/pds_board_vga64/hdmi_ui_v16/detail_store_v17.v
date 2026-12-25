// 76,800 x 15 bits with one scan-cycle read latency. Separating the
// 65536, 8192 and 4096 address regions avoids rounding up to 131072 words.
// Only complete banks are ever handed to the pixel clock by the caller.
module detail_store_v17(
    input wire clk,we,input wire [16:0] wa,input wire [14:0] word_in,
    input wire pix,input wire [16:0] ra,output wire [14:0] word_out
);
    (* syn_ramstyle="block_ram" *) reg [14:0] body[0:65535];
    (* syn_ramstyle="block_ram" *) reg [14:0] tail[0:8191];
    (* syn_ramstyle="block_ram" *) reg [14:0] last[0:4095];
    reg [14:0] p,q,r;
    reg [1:0] seg;
    always @(posedge clk)begin
        if(we && !wa[16])body[wa[15:0]]<=word_in;
        if(we && wa[16:13]==4'b1000)tail[wa[12:0]]<=word_in;
        if(we && wa[16:12]==5'b10010)last[wa[11:0]]<=word_in;
    end
    always @(posedge pix)begin
        p<=body[ra[15:0]];
        q<=tail[ra[12:0]];
        r<=last[ra[11:0]];
        seg<={ra[16],ra[13]};
    end
    assign word_out=!seg[1]?p:seg[0]?r:q;
endmodule
