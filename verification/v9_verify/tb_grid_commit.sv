
`timescale 1ns/1ps
// Stop-and-wait LUT transport and atomic activation, using the real CRC framer.
module tb_grid_commit;
    `include "grid_cases.vh"
    reg clk=0, rst_n=0, idle=1, rx=0, sop=0, eop=0;
    reg [7:0] data=0;
    always #5 clk=~clk;
    wire pkt_ok,pkt_err, wr,last,admit,installed,fault,commit,node;
    wire [23:0] addr;
    wire [7:0] byte_out,x,y;
    wire [63:0] word;
    reg [63:0] golden[0:COUNT-1];
    reg [7:0] bytes[0:SIZE-1];
    integer writes=0,commits=0,acks=0,errors=0,words=0,cycles=0;
    udp_packet_framer #(.STRICT_LUT_V9(1),.LUT_EPOCH_V9(9)) frm(
        .clk(clk),.rst_n(rst_n),.tx_start(1'b0),
        .udp_rx_valid(rx),.udp_rx_sop(sop),.udp_rx_eop(eop),.udp_rx_byte(data),
        .rx_pkt_ok(pkt_ok),.rx_pkt_err(pkt_err),
        .lut_wr_en(wr),.lut_wr_addr(addr),.lut_wr_data(byte_out),.lut_ack_req(last));
    grid_commit_v9 #(.IMG_W(W),.IMG_H(H),.EXPECT_CRC(CRC)) dut (
        .clk(clk),.rst_n(rst_n),.byte_valid(wr),.chunk_last(last),.packet_bad(pkt_err),
        .byte_address(addr),.byte_data(byte_out),.idle(idle),
        .admit(admit),.installed(installed),.fault(fault),.commit_pulse(commit),
        .node_valid(node),.node_x(x),.node_y(y),.node_data(word));
    always @(posedge clk) begin
        cycles=cycles+1;
        if(cycles>200000) $fatal(1,"timeout");
        if(!rst_n) begin words=0;end
        else begin
            if(last)acks=acks+1;
            if(pkt_err)errors=errors+1;
            if(node) begin
                if(!idle || admit || word!==golden[words] || x!==(words%GW) || y!==(words/GW))
                    $fatal(1,"torn node %0d x=%0d y=%0d",words,x,y);
                words=words+1;
                writes=writes+1;
            end
            if(commit)begin
                if(!admit || !installed || words!=COUNT)$fatal(1,"commit mismatch %0d",words);
                commits=commits+1;words=0;
            end
            if(admit && !installed)$fatal(1,"active before install");
        end
    end
    task automatic packet(input integer first,input integer count,input integer pause_cycles);
        integer j;
        begin
            for(j=0;j<count;j=j+1)begin
                @(negedge clk); rx=1;sop=(j==0);eop=(j==count-1);data=bytes[first+j];
                if(j%47==4)begin @(negedge clk);rx=0;sop=0;eop=0;end
            end
            @(negedge clk);rx=0;sop=0;eop=0;
            repeat(pause_cycles)@(negedge clk);
        end
    endtask
    task automatic idle_check(input integer expected_commits,input integer error_required);
        begin
            repeat(COUNT+25)@(negedge clk);
            if(commits!=expected_commits || words!=0 || (error_required && !fault)
                    || (admit !== (expected_commits>0)))
                $fatal(1,"rejection mismatch c=%0d expect=%0d wr=%0d fault=%0d admit=%0d",
                        commits,expected_commits,words,fault,admit);
        end
    endtask
    task automatic reset;
        begin
            @(negedge clk);rst_n=0;repeat(3)@(negedge clk);rst_n=1;
            if(installed || admit || node || commit)$fatal(1,"reset failed");
        end
    endtask
    task automatic complete;
        begin packet(A,NA,1030);packet(B,NB,1030);packet(C,NC,NC+8);end
    endtask
    initial begin
        $readmemh("udp.hex",bytes);
        $readmemh("nodes.hex",golden);
        reset;
        // Out of order, missing middle, duplicate middle, short CRC-valid payload.
        packet(B,NB,1030);idle_check(0,1);
        packet(A,NA,1030);packet(C,NC,NC+8);idle_check(0,1);
        packet(A,NA,1030);packet(B,NB,1030);packet(B,NB,1030);packet(C,NC,NC+8);idle_check(0,1);
        packet(SHORT,NSHORT,1030);idle_check(0,1);
        packet(A,NA,1030);packet(B,NB-1,1030);idle_check(0,1);
        // The body is valid at packet level but disagrees with the installed optical profile.
        packet(A,NA,1030);packet(ALT,NALT,1030);packet(C,NC,NC+8);idle_check(0,1);
        packet(BAD,NBAD,1030);idle_check(0,1);
        packet(OLD,NOLD,1030);idle_check(0,1);
        packet(ALIAS,NALIAS,1030);idle_check(0,1);
        packet(EMPTY,NEMPTY,1030);idle_check(0,1);
        packet(LONG,NLONG,1030);idle_check(0,1);
        // New SOP before previous packet ACK.
        packet(A,NA,0);packet(B,NB,1050);packet(C,NC,NC+8);idle_check(0,1);
        if(writes!=0 || errors<7)$fatal(1,"unverified write or missing errors %0d %0d",writes,errors);
        // Never install before the previous frame is drained. Break the quiet window.
        idle=0;
        complete;
        repeat(50)@(negedge clk);idle=1;repeat(12)@(negedge clk);
        idle=0;repeat(20)@(negedge clk);
        if(admit || writes!=0 || fault)$fatal(1,"premature update");
        idle=1;idle_check(1,0);
        if(writes!=COUNT || fault)$fatal(1,"first commit");
        packet(A,NA,1030);packet(ALT,NALT,1030);packet(C,NC,NC+8);idle_check(1,1);
        if(writes!=COUNT || !installed)$fatal(1,"previous profile lost");
        // While waiting to install, block new camera SOFs, even on a warm reload.
        idle=0;
        complete;
        if(admit || !installed || fault)$fatal(1,"warm admission");
        idle=1;repeat(33)@(negedge clk);
        if(words==0 || words>=COUNT)$fatal(1,"interrupted copy not exercised");
        reset;commits=0;
        packet(C,NC,NC+8);idle_check(0,1);
        complete;idle_check(1,0);
        if(fault)$fatal(1,"recovery");
        $display("PASS grid_commit nodes=%0d errors=%0d acks=%0d invalid=12 drain=1 warm=1 reset=1",COUNT,errors,acks);
        $finish;
    end
endmodule
