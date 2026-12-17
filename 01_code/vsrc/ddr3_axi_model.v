//=============================================================================
// ddr3_axi_model.v -- behavioural 256 bit AXI slave used only by Verilator
//-----------------------------------------------------------------------------
//  Stands in for the Pango DDR3 controller in simulation (the real IP is
//  encrypted / hard macro based and cannot be simulated).  It stores 32 byte
//  beats in a simple byte array and answers reads one cycle later.
//  init_done goes high after a few clocks to mimic the calibration wait.
//=============================================================================
module ddr3_axi_model #(
    parameter integer AW = 20          // 1 Mbyte
)(
    input  wire          clk,
    input  wire          rst,
    // write address channel
    input  wire [27:0]   axi_awaddr,
    input  wire          axi_awvalid,
    output wire          axi_awready,
    // write data channel
    input  wire [255:0]  axi_wdata,
    input  wire [31:0]   axi_wstrb,
    output wire          axi_wready,
    // read address channel
    input  wire [27:0]   axi_araddr,
    input  wire          axi_arvalid,
    output wire          axi_arready,
    // read data channel
    output reg  [255:0]  axi_rdata,
    output reg           axi_rvalid,
    // status
    output reg           init_done
);
    localparam integer NBEAT = (1 << AW) / 32;

    reg [7:0] mem [0:(1<<AW)-1];

    reg [27:0] aw_r, ar_r;
    reg        aw_hit, ar_pending;
    reg [7:0]  init_cnt;

    assign axi_awready = 1'b1;
    assign axi_wready  = 1'b1;
    assign axi_arready = 1'b1;

    integer i;

    always @(posedge clk) begin
        if (rst) begin
            init_done  <= 1'b0;
            init_cnt   <= 8'd0;
            aw_r       <= 28'd0;
            ar_r       <= 28'd0;
            aw_hit     <= 1'b0;
            ar_pending <= 1'b0;
            axi_rvalid <= 1'b0;
            axi_rdata  <= 256'd0;
        end else begin
            if (init_cnt != 8'hFF) begin
                init_cnt <= init_cnt + 8'd1;
                if (init_cnt == 8'h10) init_done <= 1'b1;
            end

            // ---- write ------------------------------------------------
            if (axi_awvalid && axi_awready) begin
                aw_r   <= axi_awaddr;
                aw_hit <= 1'b1;
            end
            if (aw_hit && axi_wready) begin
                for (i = 0; i < 32; i = i + 1)
                    if (axi_wstrb[i])
                        mem[{aw_r[AW-1:5], 5'd0} + i] <= axi_wdata[8*i +: 8];
                aw_hit <= 1'b0;
            end

            // ---- read -------------------------------------------------
            if (axi_arvalid && axi_arready) begin
                ar_r       <= axi_araddr;
                ar_pending <= 1'b1;
            end
            if (ar_pending) begin
                for (i = 0; i < 32; i = i + 1)
                    axi_rdata[8*i +: 8] <= mem[{ar_r[AW-1:5], 5'd0} + i];
                axi_rvalid  <= 1'b1;
                ar_pending  <= 1'b0;
            end else if (axi_rvalid) begin
                axi_rvalid <= 1'b0;
            end
        end
    end

endmodule
