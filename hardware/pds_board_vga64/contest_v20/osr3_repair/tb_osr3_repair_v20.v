`timescale 1ns/1ps
// Synthetic bytes only. The test supplies the source's frame_ok decision.
// Default: one complete exposure. +extended: also preempt a stalled body,
// accept the interrupting first byte and verify the whole following frame.
module tb_osr3_repair_v20;
    reg clk = 0, rst = 1, abort = 0;
    reg in_valid = 0, in_first = 0, in_last = 0, frame_ok = 0;
    reg [7:0] in_byte = 0;
    reg [31:0] confirm_id = 0, expected_id = 0;
    reg hold_ready = 0, allowed = 0;
    reg [15:0] pattern = 16'hc39d;
    wire out_ready = !hold_ready && (|pattern[2:0]);
    wire out_valid, out_first, out_last, out_cancel, rejected, completed;
    wire [7:0] out_byte;
    always #5 clk = !clk;
    always @(negedge clk)
        pattern <= {pattern[14:0],pattern[15]^pattern[13]^pattern[12]^pattern[10]};

    osr3_repair_v20 dut (
        .clk(clk), .rst(rst), .abort(abort),
        .in_valid(in_valid), .in_first(in_first), .in_last(in_last), .in_byte(in_byte),
        .frame_ok(frame_ok), .confirm_id(confirm_id),
        .out_ready(out_ready), .out_valid(out_valid), .out_first(out_first),
        .out_last(out_last), .out_byte(out_byte), .out_cancel(out_cancel),
        .rejected(rejected), .completed(completed)
    );

    // Independent column-major scoreboard and MSB-first polynomial.
    reg [7:0] expected [0:22783];
    function [31:0] advance;
        input [31:0] c;
        input [7:0] b;
        reg [31:0] t;
        integer j;
        begin
            t = c;
            for (j=0; j<8; j=j+1)
                t = {t[30:0],1'b0} ^ ((t[31]^b[j]) ? 32'h04c11db7 : 32'd0);
            advance = t;
        end
    endfunction
    function [31:0] digest;
        input [31:0] c;
        integer j;
        begin
            for (j=0; j<32; j=j+1) digest[j] = !c[31-j];
        end
    endfunction

    integer column = 0, offset = 0, finishes = 0, cancellations = 0, rejects = 0;
    reg stalled = 0;
    reg [9:0] held;
    reg [95:0] prefix;
    reg [31:0] check_crc, final_crc;
    reg [7:0] want;
    always @(posedge clk) if (!rst) begin
        if (rejected) rejects = rejects + 1;
        if (out_cancel) begin
            if (out_valid || !stalled || offset == 0) $fatal(1,"unexpected cancellation");
            cancellations = cancellations + 1;
            column = 0;
            offset = 0;
            allowed = 0;
        end else if (stalled && (!out_valid || {out_first,out_last,out_byte} !== held))
            $fatal(1,"backpressure changed the pending beat");
        stalled = out_valid && !out_ready;
        held = {out_first,out_last,out_byte};
        if (out_valid && (!allowed || in_valid || abort || column >= 16))
            $fatal(1,"unsolicited parity byte");
        if (out_valid && out_ready) begin
            if (out_first !== (offset == 0) || out_last !== (offset == 1439))
                $fatal(1,"bad packet boundary at %0d:%0d",column,offset);
            if (offset == 0) begin
                prefix = {"O3P1",expected_id,column[15:0],16'd16};
                check_crc = 32'hffffffff;
            end
            if (offset < 12) want = prefix[95-offset*8 -: 8];
            else if (offset < 1436) want = expected[column*1424 + offset-12];
            else begin
                final_crc = digest(check_crc);
                want = final_crc[31-(offset-1436)*8 -: 8];
            end
            if (out_byte !== want)
                $fatal(1,"mismatch at %0d:%0d, got %02x want %02x",column,offset,out_byte,want);
            if (offset < 1436) check_crc = advance(check_crc, want);
            if (offset == 1439) begin
                column = column + 1;
                offset = 0;
            end else offset = offset + 1;
        end
        if (completed) begin
            if (!allowed || column != 16 || offset != 0) $fatal(1,"incomplete parity set");
            finishes = finishes + 1;
            allowed = 0;
            column = 0;
        end
    end

    task idle;
        input integer clocks;
        begin
            repeat (clocks) begin
                @(negedge clk);
                in_valid = 0; in_first = 0; in_last = 0;
                frame_ok = 0; abort = 0;
            end
        end
    endtask

    // Only the 32-byte source header and terminal pad carry protocol
    // meaning here. The body is generated test data, not sensor evidence.
    task packet;
        input [31:0] id;
        input integer number, bytes;
        input confirm_now;
        integer k, addr;
        reg tail;
        reg [255:0] hdr;
        begin
            tail = number == 1066;
            hdr = {"OSR3",id,number[15:0],16'd1067,16'd640,16'd480,
                   32'hacd07e15,16'd99,16'hffff,tail ? 32'h76543210 : 32'd0,
                   3'b000,id[0],3'b111,tail,8'd6,8'd9,8'd5};
            for (k=0; k<bytes; k=k+1) begin
                if ((number == 16 || tail) && (k == 3 || k == 31 || k == 1423)) idle(2);
                @(negedge clk);
                abort = 0;
                in_first = k == 0;
                in_last = k == bytes-1;
                in_valid = 1;
                if (in_first && number == 0) hold_ready = 0;
                if (k < 32) in_byte = hdr[255-k*8 -: 8];
                else if (tail && ((k >= 96 && k < 128) || k >= 992)) in_byte = 0;
                else in_byte = (k*13 ^ (k>>3) ^ number*17 ^ id[7:0]) + k*(number>>4);
                addr = (number % 16)*1424 + k;
                if (number < 16) expected[addr] = in_byte;
                else expected[addr] = expected[addr] ^ in_byte;
                frame_ok = confirm_now && tail && in_last;
                confirm_id = id;
                if (frame_ok) allowed = 1;
            end
        end
    endtask

    task frame;
        input [31:0] id;
        input confirm_now;
        integer i;
        begin
            expected_id = id;
            for (i=0; i<1067; i=i+1) begin
                // Exercise both gapless headers and partial tail drains.
                if (i == 15) idle(9);
                packet(id,i,1424,confirm_now);
            end
            idle(1);
            if (!confirm_now) begin
                idle(60);
                frame_ok = 1; confirm_id = id; allowed = 1;
                idle(1);
            end
        end
    endtask

    integer n;
    initial begin
        check_crc = 32'hffffffff;
        for (n=49; n<=57; n=n+1) check_crc = advance(check_crc,n[7:0]);
        if (digest(check_crc) !== 32'hcbf43926) $fatal(1,"reference CRC failed");
        idle(4);
        rst = 0;
        packet(10,0,1424,0);
        packet(10,2,1424,0);  // missing packet
        packet(11,0,200,0);   // truncated
        packet(12,0,1424,0);
        packet(13,1,1424,0);  // another exposure
        packet(14,0,1424,0);
        idle(1);
        frame_ok = 1; confirm_id = 14; // premature confirmation
        idle(2);
        packet(15,0,1424,0);
        idle(1);
        abort = 1;
        idle(64);
        if (rejects < 5) $fatal(1,"missed a bad source case");

        frame(32'h10203040,0);
        while (finishes < 1) idle(1);
        if ($test$plusargs("extended")) begin
            frame(32'h10203041,1);
            while (offset < 37) idle(1);
            hold_ready = 1;
            idle(2);
            // No gap before this packet's first byte. It cancels the
            // partial old output and must survive as packet 0 of the next.
            frame(32'h10203042,1);
            while (finishes < 2) idle(1);
            if (cancellations != 1) $fatal(1,"missing cancellation");
        end
        idle(8);
        $display("PASS O3P1 complete=%0d cancelled=%0d rejects=%0d",finishes,cancellations,rejects);
        $finish;
    end
    initial #65000000 $fatal(1,"timeout");
endmodule
