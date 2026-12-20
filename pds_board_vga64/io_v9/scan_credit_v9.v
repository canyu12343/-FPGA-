// A bank may be shared with the writer of the NEXT generation only for rows
// already copied into the display line buffer. New frame requests invalidate
// the lease before the first credit is issued. No multi-bit CDC counters.
// Each toggle releases exactly one row. Owner is held until the reply.
// The registered active/seen pair also tells the scheduler about a new writer.
module scan_credit_v9 #(parameter ROWS=480)(
    input tx,trst,started,reply,
    input reserve,bank,mac_live,mac_bank,
    input scanning,scan_bank,input [8:0] fetched,
    output change,output request_bank,output reg token,owner
);
    reg [2:0] req_sync,ack_sync;
    reg seen,enabled;
    reg [8:0] count;
    assign change=req_sync[2]!=seen;
    assign request_bank=req_sync[2];
    wire blocked=(reserve && seen==bank) || (mac_live && seen==mac_bank) ||
                 (scanning && seen==scan_bank && count>=fetched);
    always @(posedge tx) begin
        if(trst) begin
            req_sync<=0;ack_sync<=0;seen<=0;token<=0;owner<=0;count<=0;enabled<=0;
        end else begin
            req_sync<={req_sync[1:0],started};
            ack_sync<={ack_sync[1:0],reply};
            if(change) begin
                seen<=request_bank;
                count<=0;
                enabled<=1;
            end else if(enabled && token==ack_sync[2]) begin
                if(owner!=seen) owner<=seen;
                else if(count<ROWS && !blocked) begin
                    token<=~token;
                    count<=count+1'b1;
                end
            end
        end
    end
endmodule
