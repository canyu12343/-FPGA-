// Isolated D96 post-synthesis test. DUTs and port lists are extracted
// from the selected netlist. Normal synchronous reset is exercised below.
`timescale 1ns/1ps
module GRS_INST;
    wire GRSNET = 1'b1;
endmodule

module board19_sgm_post;
    localparam integer DMAX=96, STRICT_C63=1;
    reg clk=0, reset=1, valid=0, first=0;
    reg [575:0] costs=0;
    reg [83:0] p2_bus=0;
    wire [671:0] f_path, r_path, rtl_path;
    wire f_out, r_out, rtl_out, rtl_ready, vcopy1, vcopy2;
    `include "instances.vh"
    reference_feedback #(.DMAX(96), .P1(8), .MODE_II2(0)) rtl(
        clk,!reset,valid,first,p2_bus,costs,rtl_ready,rtl_out,rtl_path);

    // The synthesized parent ties 28 unused certificate input pins to X.
    // Drive them as X. Every loaded bit must still be known and equal to
    // the legal terminal word, including the fields optimized to zero.
    localparam [511:0] CONSTANTS=512'he000f000f0000000f000f000f000f00000000000000000008000000000000000;
    reg hclk=0, hreset=1, hgrant=0;
    reg [511:0] source_word=0;
    wire [511:0] certificate_input=(source_word & ~CONSTANTS) | ({512{1'bx}} & CONSTANTS);
    wire [1159:0] header;
    integer headers=0;
    osc9_header_v12 hdr(
        .app(256'd0), .captured(768'd0), .certificate(certificate_input),
        .\engine/outq/cable (3'b100), .clk(hclk), .\engine/outq/busy (1'b0),
        .\engine/outq/send (1'b1), .\engine/outq/start (hgrant), .rst(hreset),
        .header(header));
    task htick;
        begin #25;hclk=1;#10;hclk=0;#5;end
    endtask
    task check_header;
        integer j;
        begin
            htick();htick();hreset=0;
            for(j=0;j<514;j=j+1) begin
                if(j==0) source_word=0;
                else if(j==1) source_word=~CONSTANTS;
                else source_word=(512'b1<<(j-2)) & ~CONSTANTS;
                hgrant=1;htick();hgrant=0;htick();
                if(header[511:0]!==source_word) $fatal(1,"certificate load at %0d",j);
                htick();
                if(header[519:0]!=={source_word,8'd0}) $fatal(1,"certificate shift at %0d",j);
                headers=headers+1;
            end
        end
    endtask

    // Direct source slice. This is an RTL boundary check, distinct from
    // the mapped feedback cells exercised below.
    reg [7:0] b3_best_d;
    reg [95:0] b3_mask;
    `include "indices.vh"
    integer masks=0, inside_ok=0;
    task check_indices;
        integer d,j,expect_ok;
        begin
            for (d=0;d<256;d=d+1) begin
                b3_best_d=d;
                for(j=0;j<194;j=j+1) begin
                    if(j==0) b3_mask='0;
                    else if(j==1) b3_mask='1;
                    else if(j<98) b3_mask=96'b1<<(j-2);
                    else b3_mask=~(96'b1<<(j-98));
                    #1;
                    expect_ok=0;
                    if(d>0 && d<95) expect_ok=b3_mask[d-1] && b3_mask[d+1];
                    if(b3_has_v_w !== (d<96) ||
                       b3_d0_idx !== (d<96 ? d:0) ||
                       b3_dm1_idx !== (d>0 && d<96 ? d-1:0) ||
                       b3_dp1_idx !== (d<95 ? d+1:0) ||
                       b3_intr_w !== expect_ok[0] || (^b3_nb_ok)===1'bx)
                        $fatal(1,"mask index mismatch d=%0d vector=%0d",d,j);
                    masks=masks+1;
                    inside_ok=inside_ok+expect_ok;
                end
            end
            if(masks!=49664 || inside_ok!=8930) $fatal(1,"mask coverage incomplete");
        end
    endtask

    integer prev[0:95], next_cost[0:95];
    integer n, d, p2, delta, mini, h, val, refv;
    integer active=0, stalls=0, row_count=0, resets=0;
    integer wide=0, cap=0, left=0, right=0, maxval=0;
    reg [95:0] unique_min='0;
    reg [31:0] state=32'h9c4f2251;
    function automatic [31:0] advance(input [31:0] x);
        reg [31:0] y;
        begin
            y=x^(x<<13);
            y=y^(y>>17);
            advance=y^(y<<5);
        end
    endfunction
    initial begin
        for(d=0;d<96;d=d+1) prev[d]=0;
        check_indices();
        check_header();
        for(n=0;n<768;n=n+1) begin
            reset=(n==0 || n==452 || n==453);
            valid=(n<=194 || n%13!=0) && n!=453;
            first=n<=194 ? (n<=192 && n%2==1) : (n==195 || n==454 || n%47==0);
            state=advance(state);
            p2=(n<=194 ? 44 : 12+state%33);
            for(d=0;d<12;d=d+1) p2_bus[d*7+:7]=p2;
            for(d=0;d<96;d=d+1) begin
                state=advance(state);
                if(n<=194) costs[d*6+:6]=(first && d==n/2 ? 0:63);
                else if(n%89==0) costs[d*6+:6]=0;
                else if(n%79==0) costs[d*6+:6]=63;
                else costs[d*6+:6]=state[5:0];
            end
            // Independent recurrence in 32-bit integers. No compare tree,
            // saturation shortcut or packed intermediate reuse.
            mini=128;
            for(d=0;d<96;d=d+1) if(prev[d]<mini) mini=prev[d];
            if(mini>63) $fatal(1,"broken minimum invariant");
            for(d=0;d<96;d=d+1) begin
                val=costs[d*6+:6];
                h=prev[d];
                if(d>0 && prev[d-1]+8<h) h=prev[d-1]+8;
                if(d<95 && prev[d+1]+8<h) h=prev[d+1]+8;
                delta=h-mini;
                if(reset) refv=0;
                else if(!valid) refv=prev[d];
                else if(first) refv=val;
                else begin
                    refv=val+(delta<p2 ? delta:p2);
                    if(val+h>127) wide=wide+1;
                    if(delta>p2) cap=cap+1;
                    if(d>0 && prev[d-1]+8==h && h<prev[d]) left=left+1;
                    if(d<95 && prev[d+1]+8==h && h<prev[d]) right=right+1;
                    if(n<=192 && d==(n/2)-1 && prev[d]==0) unique_min[d]=1;
                end
                if(refv<0 || refv>107) $fatal(1,"oracle bound");
                if(refv>maxval) maxval=refv;
                next_cost[d]=refv;
            end
            #25; clk=1;
            #10;
            if(rtl_ready!==1 || {f_out,r_out,rtl_out,vcopy1,vcopy2}!=={5{valid && !reset}})
                $fatal(1,"output enables at cycle %0d",n);
            for(d=0;d<96;d=d+1) begin
                if(f_path[7*d+:7]!==next_cost[d] || r_path[7*d+:7]!==next_cost[d] ||
                   rtl_path[7*d+:7]!==next_cost[d])
                    $fatal(1,"cycle=%0d d=%0d f=%0d r=%0d rtl=%0d want=%0d",
                           n,d,f_path[7*d+:7],r_path[7*d+:7],rtl_path[7*d+:7],next_cost[d]);
                prev[d]=next_cost[d];
            end
            if(reset) resets=resets+1;
            else if(!valid) stalls=stalls+1;
            else begin
                active=active+1;
                if(first) row_count=row_count+1;
            end
            #5; clk=0;
        end
        if(unique_min!=='1 || wide==0 || cap==0 || maxval!=107 ||
           left<95 || right<95 || stalls==0 || row_count<96 || resets!=3)
            $fatal(1,"arithmetic coverage incomplete");
        $display("PASS headers=%0d ticks=768 masks=%0d interior=%0d valid=%0d stalls=%0d reset=%0d rows=%0d wide=%0d cap=%0d left=%0d right=%0d max=%0d",
                 headers,masks,inside_ok,active,stalls,resets,row_count,wide,cap,left,right,maxval);
        $finish;
    end
endmodule
