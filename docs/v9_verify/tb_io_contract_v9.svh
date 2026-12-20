// INSERT INSIDE tb_depth_stream_v9, never into production RTL.
// Check all injected stimuli at the board input to stream_ok. A simulator
// that loses a hierarchical force must stop before an unrelated counter
// assertion. Leave the board AND all scoreboards unchanged.
reg reported;
always @(posedge clk) begin
    if(!rstn)reported<=0;
    else if(dut.booted && !reported &&
          ({dut.init_done,dut.ae_locked,dut.cam1_ok,dut.cam2_ok,dut.flip_hw_ok,
            dut.init_err_flags,dut.vts_locked,dut.vts_fault,dut.link} !==
           { {5{lock_ok}},4'b0000,lock_ok,1'b0,link_ok})) begin
        $display("ENV_MISMATCH req=%0d link_req=%0d init=%0d ae=%0d cam1=%0d cam2=%0d flip=%0d init_err=%x vts=%0d fault=%0d link=%0d allow=%0d line_ok=%0d dline=%0d ticks=%0d",
                lock_ok,link_ok,dut.init_done,dut.ae_locked,dut.cam1_ok,dut.cam2_ok,
                dut.flip_hw_ok,dut.init_err_flags,dut.vts_locked,dut.vts_fault,dut.link,
                dut.stream_ok,dut.line_ok,$signed(dut.pair_dline),dut.mono_time);
        reported<=1;
        $fatal(1,"simulation boundary mismatch");
    end
end

