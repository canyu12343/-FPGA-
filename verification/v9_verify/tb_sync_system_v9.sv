// Board-level COM9 fixture. The only inputs are physical pins. Hierarchical
// references below are passive probes and select one deliberately short line.
// Sensor shadow writes take effect on VSYNC via the same model as tb_control_v9.
module rgb_generator_v9 #(parameter SHIFT=0)(
    input wire pclk,rst,vs_in,href_in,truncate,
    output reg vs,output wire href,output wire [7:0] dout
);
    reg hv,go;
    reg [10:0] col;
    reg [9:0] row;
    always @(negedge pclk) begin
        if(rst)begin vs<=0;hv<=0;go<=0;col<=0;row<=0;end
        else begin
            vs<=vs_in;hv<=href_in;
            if(vs_in)begin row<=0;col<=0;go<=0;end
            else if(href_in && !hv)begin
                if(go)$fatal(1,"DVP line overlap");
                col<=0;go<=1;
            end else if(go)begin
                if(col==1279)begin col<=0;go<=0;row<=row+1;end
                else col<=col+1;
            end
        end
    end
    wire [7:0] x=col[10:3]+SHIFT;
    wire [7:0] y=row[9:2];
    wire [7:0] val=(x*71+y*23+x*y*17)^((x*x*19+y*y*7)>>2);
    wire [15:0] rgb={val[7:3],val[7:2],val[7:3]};
    assign dout=col[0] ? rgb[7:0] : rgb[15:8];
    assign href=go && !(truncate && row==1 && col==1279);
endmodule

module tb_sync_system_v9(
    input wire clk,reset,lp,rp,short_first,
    output wire uart,locked,ae,sensor_ok,failed,invalid,overflow,frozen,
    output wire [15:0] nudges,completed,
    output wire [31:0] pair_id,
    output wire signed [31:0] delta,
    output wire joined,sof,eol,done,
    output wire [7:0] left_y,right_y,
    output wire [15:0] disp
);
    wire [2:0] scl,sda;
    genvar b;
    generate for(b=0;b<3;b=b+1)begin: up
        pullup(scl[b]);pullup(sda[b]);
    end endgenerate
    wire [7:0] leds,ld,rd;
    wire reset_l,reset_r,lv,rv,lh,rh,v1,v2,h1,h2,t1,t2;
    wire [15:0] va,vb,la,lb;
    wire [19:0] ea,eb;
    wire [9:0] ga,gb;
    // 1828 ticks/HREF. The lagging camera starts 1933 ticks later.
    sensor_model_v9 #(.CLOCKS(1828),.OTHER(0),.VTS_SCALE(2)) l(clk,!reset_l,32'd0,1'b0,scl[1],sda[1],v1,h1,t1,va,la,ea,ga);
    sensor_model_v9 #(.CLOCKS(1828),.OTHER(1),.VTS_SCALE(2)) r(clk,!reset_r,32'd1933,1'b0,scl[2],sda[2],v2,h2,t2,vb,lb,eb,gb);
    reg [5:0] vls,vrs;
    always @(posedge clk)begin
        if(reset)begin vls<=0;vrs<=0;end
        else begin vls<={vls[4:0],v1};vrs<={vrs[4:0],v2};end
    end
    wire truncate=short_first && dut.u_cap_l.fb.capturing && !dut.frozen_err;
    rgb_generator_v9 #(.SHIFT(0)) left(lp,!reset_l,|vls,h1,truncate,lv,lh,ld);
    rgb_generator_v9 #(.SHIFT(7)) right(rp,!reset_r,|vrs,h2,1'b0,rv,rh,rd);

    dual_uart_sync_v9 dut(
        .clk(clk),.rstn(!reset),.key(1'b1),.uart_tx(uart),.uart_rx(1'b1),.led(leds),
        .i2c_scl(scl),.i2c_sda(sda),
        .cam1_pclk(lp),.cam1_href(lh),.cam1_vsync(lv),.cam1_data(ld),.cam1_reset(reset_l),
        .cam2_pclk(rp),.cam2_href(rh),.cam2_vsync(rv),.cam2_data(rd),.cam2_reset(reset_r));
    assign ae=dut.ae_locked;
    assign locked=dut.vts_locked;
    assign sensor_ok=dut.init_done && dut.cam1_ok && dut.cam2_ok && dut.flip_hw_ok &&
                     ea==eb && ea==20'h01f40 && ga==gb && ga==10'h03c;
    assign failed=|dut.init_err_flags || dut.vts_fault || |dut.rep_rjerr;
    assign invalid=dut.frozen_err;
    assign frozen=dut.frozen_valid;
    assign overflow=dut.tx_overflow;
    assign nudges=dut.vts_app;
    assign completed=dut.done_count;
    assign pair_id=dut.pair_id;
    assign delta=dut.pair_dt_cyc;
    assign joined=dut.rep_ov;
    assign sof=dut.rep_osof;
    assign eol=dut.rep_oeol;
    assign left_y=dut.rep_ol;
    assign right_y=dut.rep_or;
    assign disp=dut.rep_odisp;
    assign done=dut.rep_done;
endmodule
