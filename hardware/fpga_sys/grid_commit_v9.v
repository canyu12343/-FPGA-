// PG200: assemble verified UDP 0x10 chunks off the active LUT read path.
// Packet CRC is checked upstream. A whole-grid CRC and monotonic byte order
// are independently checked here. CRC detects transport errors only.
// One 4096 x 64 staging RAM for 720p. Active grids are rewritten only
// after camera admission is inhibited and all old queries have drained.
module grid_commit_v9 #(
    parameter IMG_W=1280, IMG_H=720,
    parameter [31:0] EXPECT_CRC=32'h00000000
)(
    input wire clk,rst_n,
    input wire byte_valid, chunk_last, packet_bad,
    input wire [23:0] byte_address,
    input wire [7:0] byte_data,
    input wire idle,
    output wire admit,
    output reg installed,
    output reg fault,
    output reg commit_pulse,
    output reg node_valid,
    output reg [7:0] node_x,node_y,
    output reg [63:0] node_data
);
    localparam integer GW=(IMG_W+15)/16+1;
    localparam integer GH=(IMG_H+15)/16+1;
    localparam integer N=GW*GH;
    localparam integer BYTES=8*N;
    localparam integer AW=$clog2(N);
    localparam [2:0] COLLECT=0, VERIFY=1, DRAIN=2, COPY=3, SEAL=4;
    reg [2:0] state;
    reg [23:0] expected;
    reg [31:0] check;
    reg [55:0] partial;
    reg [AW-1:0] read_index;
    reg [7:0] x,y;
    reg [3:0] quiet;
    (* syn_ramstyle = "block_ram" *) reg [63:0] stage[0:N-1];
    wire first=(byte_address==0);
    wire boundary=(byte_address[9:0]==10'h3FF)||(byte_address==BYTES-1);
    wire allowed=(first || byte_address==expected) && byte_address<BYTES && (boundary==chunk_last);
    wire write_word=rst_n && (state==COLLECT) && !packet_bad && byte_valid && allowed && (byte_address[2:0]==7);
    assign admit=installed && state==COLLECT;

    function [31:0] update_crc;
        input [31:0] c;
        input [7:0] v;
        integer k;
        reg [31:0] u;
        begin
            u=c^{24'd0,v};
            for(k=0;k<8;k=k+1)u=(u>>1)^(u[0]?32'hEDB88320:32'd0);
            update_crc=u;
        end
    endfunction

    // No RAM reset or transparent read bypass; read and write phases disjoint.
    always @(posedge clk) begin
        if(write_word) stage[byte_address[AW+2:3]]<={byte_data,partial};
        if(state==COPY)node_data<=stage[read_index];
    end

    always @(posedge clk) begin
        if(!rst_n) begin
            state<=COLLECT; installed<=0; fault<=0; commit_pulse<=0;
            expected<=0; check<=32'hFFFFFFFF; partial<=0;
            read_index<=0; quiet<=0; x<=0; y<=0;
            node_valid<=0; node_x<=0; node_y<=0;
        end else begin
            node_valid<=0;
            commit_pulse<=0;
            if(state!=COLLECT && (packet_bad || byte_valid || chunk_last))fault<=1;
            case(state)
                COLLECT: begin
                    if(packet_bad || (chunk_last && !byte_valid) || (byte_valid && !allowed)) begin
                        fault<=1; expected<=0; check<=32'hFFFFFFFF;
                    end else if(byte_valid)begin
                        if(first)fault<=0;
                        check<=update_crc(first?32'hFFFFFFFF:check,byte_data);
                        partial<={byte_data,partial[55:8]};
                        expected<=byte_address+1'b1;
                        if(byte_address==BYTES-1)state<=VERIFY;
                    end
                end
                VERIFY: begin
                    expected<=0; quiet<=0;
                    if((~check)==EXPECT_CRC)state<=DRAIN;
                    else begin state<=COLLECT;fault<=1;end
                end
                DRAIN: begin
                    // Includes the registered query and LUT tail even when
                    // draining a flushed stream with no remaining credits.
                    if(!idle)quiet<=0;
                    else if(quiet==15)begin
                        state<=COPY; read_index<=0; x<=0; y<=0;
                    end else quiet<=quiet+1'b1;
                end
                COPY: begin
                    node_valid<=1;
                    node_x<=x;node_y<=y;
                    if(x==GW-1)begin x<=0;y<=y+1'b1;end
                    else x<=x+1'b1;
                    if(read_index==N-1)state<=SEAL;
                    else read_index<=read_index+1'b1;
                end
                SEAL: begin
                    // The active grids latch the final registered word here.
                    state<=COLLECT;installed<=1;commit_pulse<=1;
                end
                default:begin state<=COLLECT;installed<=0;expected<=0;fault<=1;end
            endcase
        end
    end
endmodule
