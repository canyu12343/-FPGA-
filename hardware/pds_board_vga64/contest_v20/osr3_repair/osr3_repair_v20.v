// Optional OSR3 TX tap. One clock domain. All decisions are synchronous.
// in_valid marks an actual payload byte, never MAC preamble/IP/UDP/FCS.
// in_first and in_last qualify bytes 0 and 1423. Gaps and adjacent packets
// are legal. There is deliberately no ready/hold path to the original MAC.
// Pulse frame_ok with confirm_id on or after the last original byte only
// once the original transmission is known good. Abort any source failure.
//
// The consumer stages a datagram until out_valid && out_ready && out_last.
// out_cancel invalidates its uncommitted bytes, even during backpressure.
// A new original always wins. An already launched wire datagram cannot be
// cancelled, so do not wire this cancellable stream straight to GMII.
module osr3_repair_v20 (
    input  wire        clk, rst, abort,
    input  wire        in_valid, in_first, in_last,
    input  wire [7:0]  in_byte,
    input  wire        frame_ok,
    input  wire [31:0] confirm_id,
    input  wire        out_ready,
    output wire        out_valid, out_first, out_last,
    output wire [7:0]  out_byte,
    output wire        out_cancel,
    output reg         rejected, completed
);
    localparam [10:0] SRC_LAST = 11'd1423, DATA_LAST = 11'd1435, TX_LAST = 11'd1439;
    localparam [15:0] FINAL_PACKET = 16'd1066;
    reg opened, tracking, sealed, confirmed, written, sending, have_id;
    reg [10:0] rx_pos, ram_pos, tx_pos;
    reg [3:0] tx_column;
    reg [31:0] sequence_id, crc;
    reg [15:0] ordinal;
    reg [63:0] identity;
    reg swap;

    // Delay the stream through its own 32-byte header. On header byte 31
    // the LAST byte of the preceding packet can still enter the RMW stage.
    // The new column is in effect on the following edge, at delayed byte 0.
    // Drain across idle gaps between packets, freeze on intra-packet gaps.
    reg [255:0] history;
    reg [31:0] present;
    wire shift = in_valid || !opened;
    wire [255:0] header = {history[247:0], in_byte};
    wire [31:0] fid = header[223:192];
    wire [15:0] packet = header[191:176];
    wire leading = packet == 0;
    wire terminal = packet == FINAL_PACKET;
    wire [31:0] delta = fid - sequence_id;
    wire fresh = !have_id || (delta != 0 && !delta[31]);
    wire same = tracking && fid == sequence_id && packet == ordinal + 16'd1 &&
                header[127:64] == identity && header[28] == swap;
    wire header_end = in_valid && opened && !in_first && rx_pos == 11'd31;
    wire format_ok = header[255:224] == 32'h4f535233 && packet <= FINAL_PACKET &&
                     header[175:128] == {16'd1067, 16'd640, 16'd480} &&
                     header[127:96] != 0 && header[95:80] == 16'd99 &&
                     (header[79:64] <= 1 || header[79:64] == 16'hffff) &&
                     (terminal || header[63:32] == 0) &&
                     header[31:0] == {3'b000,header[28],3'b111,terminal,8'd6,8'd9,8'd5} &&
                     (leading ? fresh : same);
    wire bad_marker = in_valid && (in_first ? (opened || in_last) :
                      (!opened || (in_last != (rx_pos == SRC_LAST))));
    wire pad = (rx_pos >= 11'd96 && rx_pos < 11'd128) || rx_pos >= 11'd992;
    wire bad_pad = in_valid && opened && !in_first && tracking &&
                   ordinal == FINAL_PACKET && pad && in_byte != 0;
    wire frame_end = in_valid && opened && !in_first && in_last && rx_pos == SRC_LAST &&
                     tracking && ordinal == FINAL_PACKET;
    wire bad_confirm = frame_ok && (confirm_id != sequence_id || confirmed ||
                                   !(frame_end || (sealed && !in_valid)));
    wire cut = abort || bad_marker || (header_end && !format_ok) || bad_pad ||
               bad_confirm || (in_valid && sealed);

    // A new first byte may itself interrupt an old datagram. Retain that
    // byte on preemption, but never retain an input on reset or source abort.
    always @(posedge clk) begin
        if (rst || abort) begin
            opened <= 0;
            rx_pos <= 0;
            present <= 0;
        end else begin
            if (shift) begin
                history <= header;
                present <= {present[30:0], in_valid};
            end
            if (in_valid && in_first && !in_last) begin
                opened <= 1;
                rx_pos <= 1;
            end else if (cut || (in_valid && in_last)) begin
                opened <= 0;
                rx_pos <= 0;
            end else if (in_valid) rx_pos <= rx_pos + 1'b1;
        end
    end

    // Address = 16 * byte offset + column. One synchronous read port and
    // one delayed write port, with no RAM reset and no read on packets 0..15.
    (* syn_ramstyle="block_ram" *) reg [7:0] sums [0:22783];
    reg [7:0] old_byte, delayed;
    reg [14:0] delayed_addr;
    reg write_en, overwrite, last_write;
    wire take = tracking && shift && present[31] && !sending && !cut;
    wire [14:0] incoming = {ram_pos, ordinal[3:0]};
    wire accepted = out_valid && out_ready;
    // On accepting header byte 11 request byte 0, then request the next
    // address only on an accepted data byte. A stall holds old_byte stable.
    wire prefetch = accepted && tx_pos >= 11'd11 && tx_pos < DATA_LAST;
    wire [10:0] next_offset = tx_pos - 11'd11;
    wire [14:0] read_addr = prefetch ? {next_offset, tx_column} : incoming;
    wire commit = write_en && !cut && !rst;
    always @(posedge clk) begin
        if (prefetch || (take && ordinal >= 16))
            old_byte <= sums[read_addr];
        if (commit) sums[delayed_addr] <= overwrite ? delayed : old_byte ^ delayed;
    end
    always @(posedge clk) begin
        write_en <= !rst && take;
        if (take) begin
            delayed <= history[255:248];
            delayed_addr <= incoming;
            overwrite <= ordinal < 16;
            last_write <= ordinal == FINAL_PACKET && ram_pos == SRC_LAST;
        end
        if (rst || cut || header_end) ram_pos <= 0;
        else if (take) ram_pos <= ram_pos == SRC_LAST ? 0 : ram_pos + 1'b1;
    end

    wire final_transfer = accepted && tx_pos == TX_LAST && tx_column == 15;
    always @(posedge clk) begin
        rejected <= 0;
        completed <= 0;
        if (rst || cut || final_transfer) begin
            tracking <= 0;
            sealed <= 0;
            confirmed <= 0;
            written <= 0;
            ordinal <= 0;
            if (rst) begin
                have_id <= 0;
                sequence_id <= 0;
                identity <= 0;
                swap <= 0;
            end else begin
                completed <= final_transfer;
                rejected <= cut && (tracking || opened || in_first || frame_ok);
            end
        end else begin
            if (header_end) begin
                ordinal <= packet;
                if (leading) begin
                    rejected <= tracking;
                    tracking <= 1;
                    have_id <= 1;
                    sequence_id <= fid;
                    identity <= header[127:64];
                    swap <= header[28];
                end
            end
            if (frame_end) sealed <= 1;
            if (frame_ok) confirmed <= 1;
            if (commit && last_write) written <= 1;
        end
    end

    // Reflected IEEE CRC32, identical to zlib.crc32. Only the final
    // serialization is big endian. No UDP or Ethernet bytes participate.
    function [31:0] step;
        input [31:0] value;
        input [7:0] octet;
        integer i;
        reg [31:0] a;
        begin
            a = value;
            for (i = 0; i < 8; i = i + 1)
                a = (a >> 1) ^ ((a[0] ^ octet[i]) ? 32'hedb88320 : 32'd0);
            step = a;
        end
    endfunction
    reg [7:0] oct;
    always @* begin
        if (tx_pos < 12) begin
            case (tx_pos[3:0])
                0: oct = 8'h4f;
                1: oct = 8'h33;
                2: oct = 8'h50;
                3: oct = 8'h31;
                4: oct = sequence_id[31:24];
                5: oct = sequence_id[23:16];
                6: oct = sequence_id[15:8];
                7: oct = sequence_id[7:0];
                9: oct = {4'd0, tx_column};
                11: oct = 8'd16;
                default: oct = 0;
            endcase
        end else if (tx_pos <= DATA_LAST) oct = old_byte;
        else begin
            case (tx_pos[1:0])
                0: oct = ~crc[31:24];
                1: oct = ~crc[23:16];
                2: oct = ~crc[15:8];
                default: oct = ~crc[7:0];
            endcase
        end
    end
    assign out_valid = sending && !cut && !rst;
    assign out_cancel = sending && (cut || rst);
    assign out_first = out_valid && tx_pos == 0;
    assign out_last = out_valid && tx_pos == TX_LAST;
    assign out_byte = oct;
    always @(posedge clk) begin
        if (rst || cut || final_transfer) begin
            sending <= 0;
            tx_pos <= 0;
            tx_column <= 0;
            crc <= 32'hffffffff;
        end else if (!sending) begin
            if (sealed && confirmed && written) sending <= 1;
        end else if (accepted) begin
            if (tx_pos == TX_LAST) begin
                tx_column <= tx_column + 1'b1;
                tx_pos <= 0;
                crc <= 32'hffffffff;
            end else begin
                tx_pos <= tx_pos + 1'b1;
                if (tx_pos <= DATA_LAST) crc <= step(crc, oct);
            end
        end
    end
endmodule
