//=============================================================================
// pll45_sim_stub.v -- Verilator only stand-in for the Pango PLL hard macro
//-----------------------------------------------------------------------------
// The synthesis flow uses vsrc/pll45_ip.v (a gpll instance that multiplies the
// 27 MHz board clock up to 111.48 MHz).  Vendor primitives cannot be simulated
// with Verilator, so the simulation build links this stub instead and drives the
// SoC with the testbench clock directly (1 testbench cycle = 1 core clock).
//=============================================================================
module pll45 (
    input  wire clkin1,
    output wire clkout0,
    output wire lock
);
    assign clkout0 = clkin1;
    assign lock    = 1'b1;
endmodule
