// 16 banks, each holding the last 8 columns with that residue.
// A2 captures one column. R1 samples the exposed bank outputs on the
// following edge. There is no pipeline slot between these two edges.
// Valid only after WIN_LAG >= 128, as checked when staging production D96.
module zncc_bank_v10 (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          flush,
    input  wire          step,
    input  wire [3:0]    write_lo,  // index of the column on this edge
    input  wire [15:0]   q6,
    input  wire [120:0]  column,
    output wire [1935:0] picked
);
    // The reference uses (q6+32)>>6 then adds 11, modulo 128.
    // The next 16 columns cover every bank once. At bank b the newest
    // available lag k is (write_lo-b) mod 16, and older entries are k+16*j.
    wire [6:0] lag = q6[12:6] + 7'd11 + {6'b0,q6[5]};
    genvar b;
    generate
    for (b=0;b<16;b=b+1) begin: banks
        wire [3:0] newest_lag = write_lo - b[3:0];
        wire [2:0] age = lag[6:4] - {2'b0,(newest_lag > lag[3:0])};
        reg [2:0] read_age;
        reg [120:0] history [0:7];
        integer j;
        always @(posedge clk) begin
            if (!rst_n || flush)
                read_age <= 3'd0;
            else if (step) begin
                read_age <= age;
                if (write_lo == b[3:0]) begin
                    // No bulk reset of history. All 128 entries are
                    // overwritten before the first permitted R1 token.
                    history[0] <= column;
                    for (j=1;j<8;j=j+1)
                        history[j] <= history[j-1];
                end
            end
        end
        assign picked[b*121+:121] = history[read_age];
    end
    endgenerate
endmodule
