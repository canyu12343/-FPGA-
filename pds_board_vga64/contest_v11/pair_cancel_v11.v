// Source-side cancellation is reported by the row pairer on the cycle
// when it drops its current ownership. Break the long pairer -> watchdog
// path. The same child must still own the outstanding descriptor. A
// watchdog already in progress takes priority and is never counted twice.
module pair_cancel_v11 (
    input wire clk, rst_n, cancel,
    input wire writing, waiting, active, flush, mask_busy,
    output wire discard
);
    wire owned=writing || waiting || active;
    reg cancel_q;
    always @(posedge clk) begin
        if (!rst_n) cancel_q<=1'b0;
        else cancel_q<=cancel && owned && !flush && !mask_busy;
    end
    assign discard=cancel_q && owned && !flush && !mask_busy;
endmodule
