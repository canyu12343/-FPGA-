// One RGB565 camera bank. 640x480 decimated by 2 in both axes is
// 76,800 words. Separate the high address bit to avoid a 131,072-word
// physical allocation. The two memories together consume 81,920 words.
// The parent publishes complete frames and prevents read/write ownership
// overlap. The read latency remains one pixel clock.
module duo_store(
    input pclk,we,
    input [16:0] wr_addr,
    input [15:0] data,
    input pix,
    input [16:0] rd_addr,
    output [15:0] q
);
    reg [15:0] first [0:65535];
    reg [15:0] tail [0:16383];
    reg [15:0] q0,q1;
    reg high;
    always @(posedge pclk) begin
        if (we && !wr_addr[16]) first[wr_addr[15:0]]<=data;
        if (we && wr_addr[16]) tail[wr_addr[13:0]]<=data;
    end
    always @(posedge pix) begin
        q0<=first[rd_addr[15:0]];
        q1<=tail[rd_addr[13:0]];
        high<=rd_addr[16];
    end
    assign q=high ? q1 : q0;
endmodule
