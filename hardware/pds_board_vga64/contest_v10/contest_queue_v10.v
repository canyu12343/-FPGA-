// Frame transactions cross clocks in 192-pixel blocks. The terminal block
// remains private until the camera end markers AND the core completion have
// been checked. On error, earlier datagrams cannot complete a host frame.
// Each domain has a synchronous reset released from the same board reset.
module contest_queue_v10 #(
    parameter W=640,H=480,AW=4,
    parameter [31:0] CAL_ID=0, parameter [15:0] EPOCH=1,
    parameter CALIBRATED=0,SWAP=0
)(
    input clk,rst,open_frame,accept,abort_frame,
    input [31:0] fid,input signed [15:0] dline,
    input valid,sof,eol,input [55:0] pixel,input [511:0] certificate,
    output reg active,complete,failed,output reg [31:0] commits,rejects,overruns,
    input tx,trst,link,output wire tx_en,output wire [7:0] octet
);
    localparam DEPTH=1<<AW;
    localparam [15:0] BLOCKS=W*H/192;
    (* syn_ramstyle="block_ram" *) reg [55:0] payload[0:DEPTH*256-1];
    (* syn_ramstyle="block_ram" *) reg [95:0] tags[0:DEPTH-1];
    reg [AW:0] wp,wg,rp,rg;
    (* ASYNC_REG="TRUE" *) reg [AW:0] rs1,rs2,ws1,ws2;
    wire [AW:0] wn=wp+1'b1,rn=rp+1'b1;
    wire full=wg=={~rs2[AW:AW-1],rs2[AW-2:0]};
    wire empty=rg==ws2;
    wire [AW-1:0] wslot=wp[AW-1:0],rslot=rp[AW-1:0];
    reg [31:0] id,crc;
    reg [15:0] index,skew;
    reg [7:0] addr;
    reg [11:0] x,y;
    wire [31:0] updated;
    contest_crc_v9 checker56(crc,pixel,updated);
    wire bad_marker=(sof!=((x==0)&&(y==0))) || (eol!=(x==W-1));
    wire push=active && valid && !failed && !complete && !abort_frame && !accept && !open_frame && !bad_marker && !full;
    wire emit=push && (addr==191) && index!=BLOCKS-1;
    wire commit=active && accept && !abort_frame && !open_frame && !valid && complete && !failed && !full;
    always @(posedge clk) begin
        if(push) payload[{wslot,addr}]<=pixel;
        if(emit || commit) tags[wslot]<={id,index,skew,commit ? ~crc : 32'd0};
    end
    always @(posedge clk) begin
        if(rst) begin
            wp<=0;wg<=0;rs1<=0;rs2<=0;
            active<=0;complete<=0;failed<=0;id<=0;skew<=0;
            index<=0;addr<=0;crc<=32'hffffffff;x<=0;y<=0;
            commits<=0;rejects<=0;overruns<=0;
        end else begin
            rs1<=rg;rs2<=rs1;
            if(emit || commit) begin wp<=wn;wg<=wn^(wn>>1);end
            if(open_frame) begin
                // The first possible sample comes after the descriptor.
                if(active) rejects<=rejects+1'b1;
                id<=fid;skew<=dline;active<=1;complete<=0;
                failed<=valid || accept || abort_frame;
                index<=0;addr<=0;crc<=32'hffffffff;x<=0;y<=0;
            end else if(active && (abort_frame || accept)) begin
                if(commit) commits<=commits+1'b1;
                else rejects<=rejects+1'b1;
                active<=0;failed<=0;complete<=0;
            end else if(active && valid && !failed) begin
                if(!push) begin
                    failed<=1;
                    if(full) overruns<=overruns+1'b1;
                end else begin
                    crc<=updated;
                    addr<=addr==191 ? 0:addr+1'b1;
                    if(emit) index<=index+1'b1;
                    if(eol) begin
                        x<=0;
                        if(y==H-1) complete<=1;
                        else y<=y+1'b1;
                    end else x<=x+1'b1;
                end
            end
        end
    end

    // The terminal descriptor is a bundled-data mailbox. Its owner is
    // the terminal FIFO slot. Before a second frame can commit, at least
    // BLOCKS-1 new tags must enter a FIFO with DEPTH < BLOCKS. That forces
    // the previous terminal slot to be consumed even if tx was stopped.
    // Data is sampled twice before the corresponding Gray token is acted on.
    reg [511:0] terminal,cert1,cert2;
    always @(posedge clk)if(commit)terminal<=certificate;
    always @(posedge tx)begin cert1<=terminal;cert2<=cert1;end
    reg [95:0] meta;
    reg [55:0] datum;
    wire [7:0] rd;
    wire busy,done,wire_valid;
    // Load the MAC header from a registered one-cycle grant. The slot
    // cannot disappear during prefetch: only 'done' advances the read
    // pointer, and it is excluded while issuing. The writer cannot lap
    // the reader. This preserves the memory read and certificate latency.
    (* syn_preserve=1 *) reg issue;
    reg send;
    (* ASYNC_REG="TRUE" *) reg [2:0] cable;
    wire start=issue;
    always @(posedge tx) begin
        meta<=tags[rslot];
        datum<=payload[{rslot,rd}];
    end
    always @(posedge tx) begin
        if(trst) begin
            rp<=0;rg<=0;ws1<=0;ws2<=0;issue<=0;send<=0;cable<=0;
        end else begin
            ws1<=wg;ws2<=ws1;cable<={cable[1:0],link};
            issue<=!empty && !busy && !done && !issue;
            if(start) send<=cable[2];
            else if(!cable[2]) send<=0;
            if(done) begin rp<=rn;rg<=rn^(rn>>1);end
        end
    end
    contest_mac_v9 #(.W(W),.H(H),.CAL_ID(CAL_ID),.EPOCH(EPOCH),.CALIBRATED(CALIBRATED),.SWAP(SWAP))
        mac(tx,trst,start,cert2,meta,busy,done,rd,datum,wire_valid,octet);
    assign tx_en=wire_valid && send;
endmodule
