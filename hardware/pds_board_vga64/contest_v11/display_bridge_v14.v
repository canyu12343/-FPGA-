// Keep the sensor and PHY resets independent of the display device.
// The bus and output registers are the same modules as the isolated 720p
// instrument. A register echo and completed status read certify the bus,
// never the presence or the decoded pixels of an HDMI sink.
module display_bridge_v14 #(
    parameter integer COOLDOWN=5400000
)(
    input clk, rst, input pix, input [26:0] video,
    inout scl, sda, output reset_n,
    output pix_clk, output [26:0] pads,
    output ready, fault
);
    wire [5:0] step;
    wire [2:0] code;
    wire [7:0] echo_value, raw_status;
    wire [15:0] samples;
    reg [1:0] retries;
    reg [22:0] idle_cycles;
    reg reset_controller, confirmed;
    wire restarting = reset_controller || rst;
    wire problem = |code;
    assign ready = confirmed && !problem && !restarting;
    assign fault = problem && retries==3 && !restarting;
    probe_control setup(clk,restarting,scl,sda,reset_n,step,code,
                        echo_value,raw_status,samples);
    probe_pads pins(pix,video,pix_clk,pads);
    always @(posedge clk) begin
        if (rst) begin
            retries<=0;
            idle_cycles<=0;
            reset_controller<=0;
            confirmed<=0;
        end else if (reset_controller) begin
            reset_controller<=0;
            confirmed<=0;
        end else if (problem) begin
            confirmed<=0;
            if (retries!=3) begin
                if (idle_cycles>=COOLDOWN-1) begin
                    idle_cycles<=0;
                    reset_controller<=1;
                    retries<=retries+1'b1;
                end else idle_cycles<=idle_cycles+1'b1;
            end
        end else if (step==51 && echo_value==8'h5a && samples!=0) begin
            // Latch the first successful poll so wrap of the 16-bit
            // counter cannot create a false outage during a long run.
            confirmed<=1;
            idle_cycles<=0;
        end
    end
endmodule
