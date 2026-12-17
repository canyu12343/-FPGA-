//=============================================================================
// frame_store.v -- frame buffer RAM (write in the pixel clock domain,
//                  read in the system clock domain)
//-----------------------------------------------------------------------------
//  One byte per pixel, address = y * W + x (the grabber keeps the counter, so
//  no multiplier is needed anywhere).
//
//  Write port : camera pixel clock, one byte per valid pixel
//  Read port  : system clock, asynchronous (the frame is only read after the
//               grabber reported the frame as complete)
//
//  The array has exactly one writer and one reader, which keeps both Verilator
//  and PDS happy (PDS infers a simple dual port DRAM).  The backend can be
//  replaced by the Pango DDR3 controller later without touching the grabber:
//  the interface is just we/addr/wdata and re/addr/rdata.
//=============================================================================
module frame_store #(
    parameter integer AW = 19,          // 524288 bytes: one 640x480 frame
    parameter integer DW = 8
)(
    // write port (pixel clock domain)
    input  wire          wclk,
    input  wire          wrst,
    input  wire          we,
    input  wire [AW-1:0] waddr,
    input  wire [DW-1:0] wdata,
    // read port (system clock domain)
    input  wire          rclk,
    input  wire          re,
    input  wire [AW-1:0] raddr,
    output reg  [DW-1:0] rdata
);
    reg [DW-1:0] mem [0:(1<<AW)-1];

    always @(posedge wclk) begin
        if (we)
            mem[waddr] <= wdata;
    end

    always @(posedge rclk) begin
        if (re)
            rdata <= mem[raddr];
    end
endmodule
