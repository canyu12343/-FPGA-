//=============================================================================
// cdc_fifo.v -- generic asynchronous FIFO (gray code pointers)
//-----------------------------------------------------------------------------
//  Write side and read side run on unrelated clocks.  Depth is 2**AW entries.
//  Standard Cummings style: binary + gray pointers, two flip flop synchronisers
//  per direction.  Only the pointers cross the boundary, never the data.
//=============================================================================
module cdc_fifo #(
    parameter integer DW = 8,
    parameter integer AW = 4
)(
    input  wire          wclk,
    input  wire          wrst,
    input  wire          wen,
    input  wire [DW-1:0] wdata,
    output wire          wfull,
    input  wire          rclk,
    input  wire          rrst,
    input  wire          ren,
    output wire [DW-1:0] rdata,
    output wire          rempty
);
    reg [DW-1:0] mem [0:(1<<AW)-1];

    reg  [AW:0] wbin, wgray, rbin, rgray;
    reg  [AW:0] wq1_rgray, wq2_rgray;      // read pointer into the write domain
    reg  [AW:0] rq1_wgray, rq2_wgray;      // write pointer into the read domain

    // ---- write side ----------------------------------------------------
    wire [AW:0] wbin_nxt  = wbin + {{AW{1'b0}}, (wen && !wfull)};
    wire [AW:0] wgray_nxt = (wbin_nxt >> 1) ^ wbin_nxt;

    always @(posedge wclk) begin
        if (wen && !wfull)
            mem[wbin[AW-1:0]] <= wdata;
    end

    always @(posedge wclk) begin
        if (wrst) begin
            wbin <= {(AW+1){1'b0}};
            wgray<= {(AW+1){1'b0}};
            wq1_rgray <= {(AW+1){1'b0}};
            wq2_rgray <= {(AW+1){1'b0}};
        end else begin
            wbin  <= wbin_nxt;
            wgray <= wgray_nxt;
            wq1_rgray <= rgray;
            wq2_rgray <= wq1_rgray;
        end
    end

    assign wfull = (wgray_nxt == {~wq2_rgray[AW:AW-1], wq2_rgray[AW-2:0]});

    // ---- read side -----------------------------------------------------
    wire [AW:0] rbin_nxt  = rbin + {{AW{1'b0}}, (ren && !rempty)};
    wire [AW:0] rgray_nxt = (rbin_nxt >> 1) ^ rbin_nxt;

    always @(posedge rclk) begin
        if (rrst) begin
            rbin <= {(AW+1){1'b0}};
            rgray<= {(AW+1){1'b0}};
            rq1_wgray <= {(AW+1){1'b0}};
            rq2_wgray <= {(AW+1){1'b0}};
        end else begin
            rbin  <= rbin_nxt;
            rgray <= rgray_nxt;
            rq1_wgray <= wgray;
            rq2_wgray <= rq1_wgray;
        end
    end

    assign rempty = (rgray == rq2_wgray);
    assign rdata  = mem[rbin[AW-1:0]];

endmodule
