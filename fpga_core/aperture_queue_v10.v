// Accept a new SOF even if *part* of the predecessor's 3W+3 zero flush
// is already in the line stores. Retiming a partial flush cannot be done by
// clearing drain_rem alone. In the ordinary isolated frame or contiguous case,
// no input is queued and the path has zero extra clocks.
//
// Contract: at most one real sample every INTERVAL clocks, including SOF.
// Partial flush starts only when the head is empty. It lasts at most
// LAG*INTERVAL clocks. During that time at most LAG real samples arrive.
// After service resumes, occupancy cannot grow until the next empty state.
// Head bypass and distinct RAM slots avoid reliance on write-first reads.
module aperture_queue_v10 #(
    parameter LAG = 3*640+3,
    parameter INTERVAL = 1,
    parameter WIDTH = 21
)(
    input wire clk,rst_n,
    input wire flushing,
    input wire s_valid,
    input wire [WIDTH-1:0] s_data,
    output wire m_valid,
    output wire [WIDTH-1:0] m_data,
    output reg fault
);
    localparam DEPTH=LAG+4;
    localparam AW=$clog2(DEPTH+1);
    (* syn_ramstyle = "block_ram" *) reg [WIDTH-1:0] queue [0:DEPTH-1];
    reg [AW-1:0] wr,rd,count;
    reg [WIDTH-1:0] head_ram,head_direct;
    reg head_live,direct,previous;
    wire permit=(!flushing) && (INTERVAL==1 || !previous);
    assign m_valid=!fault && permit && (head_live || s_valid);
    assign m_data=head_live ? (direct ? head_direct : head_ram) : s_data;
    wire occupy=s_valid && (head_live || !permit);
    wire advance=!head_live || m_valid;
    wire read_mem=advance && (count!=0);
    wire from_wire=advance && (count==0) && occupy;
    wire store=occupy && !from_wire;
    always @(posedge clk) begin
        if (read_mem) head_ram<=queue[rd];
        if (store) queue[wr]<=s_data;
    end
    always @(posedge clk) begin
        if (!rst_n) begin
            wr<=0; rd<=0; count<=0;
            direct<=0; head_live<=0; previous<=0; fault<=0;
        end else begin
            previous<=m_valid;
            if (advance) begin
                head_live<=read_mem || from_wire;
                direct<=from_wire;
                if (from_wire) head_direct<=s_data;
            end
            if (store) wr<=wr==DEPTH-1 ? 0 : wr+1'b1;
            if (read_mem) rd<=rd==DEPTH-1 ? 0 : rd+1'b1;
            if (store && !read_mem) count<=count+1'b1;
            if (read_mem && !store) count<=count-1'b1;
            if (store && count>=DEPTH-1) fault<=1'b1;
        end
    end
endmodule

