// Only for a streaming bench. These three drivers represent already
// initialized peripherals, originally injected through hierarchical force.
// NO board or FPGA design may compile this file. Verify the actual SCCB,
// servo and MDIO engines separately (including real board tests).
module ov5640_dual_init_sync #(
    parameter integer FRAME_SYNC=1,CLK_FREQ=27000000,POR_CYCLES=675000,
    RST_CYCLES=270000,AE_CYCLES=2700000,I2C_TIMEOUT=270000
)(
    input clk,rst,inout [2:0] i2c_scl,i2c_sda,
    output cam1_ok,cam2_ok,ae_locked,init_done,
    input vsync1,vsync2,
    output flip_verified,output [1:0] first_bad_bus,output [15:0] first_bad_addr,
    output [7:0] first_expected,first_actual,output [1:0] retry_count,
    input vts_valid,vts_eye,input [15:0] vts_value,
    output vts_ready,vts_done,vts_failed,output [3:0] err_flags
);
   assign {cam1_ok,cam2_ok,ae_locked,init_done,flip_verified}={5{tb_depth_stream_v9.lock_ok}};
   assign {first_bad_bus,first_bad_addr,first_expected,first_actual,retry_count}=36'b0;
   assign {vts_ready,vts_done,vts_failed,err_flags}=7'b0;
   assign i2c_scl=3'bzzz;
   assign i2c_sda=3'bzzz;
endmodule

module vts_servo_v7 #(parameter integer NOMINAL=984,MAX_STEP=8,STALE_CYC=5400000)(
    input clk,rst_n,enable,pair_valid,line_ok,input signed [15:0] dline,
    output cmd_valid,cmd_eye,output [15:0] cmd_value,
    input cmd_ready,cmd_done,cmd_failed,output locked,fault,output [15:0] corrections
);
   assign locked=tb_depth_stream_v9.lock_ok;
   assign {cmd_valid,cmd_eye,cmd_value,fault,corrections}=35'b0;
endmodule

module phy_v8(input clk,rst,output mdc,inout mdio,output link,found);
   assign link=tb_depth_stream_v9.link_ok;
   assign found=1;
   assign mdc=0;
   assign mdio=1'bz;
endmodule

