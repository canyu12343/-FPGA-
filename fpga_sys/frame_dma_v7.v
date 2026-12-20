// DDR user-side contract, single clock. Byte addresses, aligned 128-bit beats.
// Controller accepts every wr_v && wr_ready. Exactly one ordered fence response
// (wr_done + aggregate wr_error) AFTER the last beat, even for poisoned frames.
// At most one read beat outstanding. No fall-through (minimum latency one cycle).
// Input cannot stall. On missing beats abort the frame and close it with a fence.
// W must be a multiple of four. W*H <= 1048576. Three slots, one writer, one queued, one reader.
module frame_dma_v7 #(parameter integer W=1280,H=720)(
 input wire clk,rst_n,
 input wire valid,sof,eol,input wire [31:0] pixel,fid,input wire [15:0] epoch,
 input wire [7:0] flags,input wire poison,
 output reg wr_v,input wire wr_ready,output reg [27:0] wr_addr,
 output reg [127:0] wr_data,output reg wr_last,input wire wr_done,wr_error,
 output wire rd_v,input wire rd_ready,output wire [27:0] rd_addr,
 input wire rd_done,rd_error,input wire [127:0] rd_data,
 output wire out_valid,input wire out_ready,output wire out_sof,out_eol,
 output wire [31:0] out_pixel,output reg [31:0] out_fid,output reg [15:0] out_epoch,
 output reg [7:0] out_flags,output reg [31:0] dropped,committed,read_errors,missed_sof
);
 localparam BEATS=W*H/4;
 localparam WAIT_SOF=0,CAP=1,ABORT_FRAME=2,FENCE=3;
 reg [1:0] state,ws,qs,rs;
 reg q_valid,reading,wait_rd,have_word,bad;
 reg [31:0] wf,qf;
 reg [15:0] we,qe;
 reg [7:0] wf_flags,qflags;
 reg [11:0] x,rx;
 reg [19:0] wi,ri;
 reg [1:0] sub;
 reg [95:0] pack;
 reg [127:0] word;
 wire acquire=q_valid && !reading;
 wire commit=state==FENCE && wr_done && !bad && !wr_error;
 wire pop=out_valid && out_ready;
 wire [1:0] free_slot=(ws!=0 && (!reading || rs!=0)) ? 0 :
                      (ws!=1 && (!reading || rs!=1)) ? 1 : 2;
 // On simultaneous acquisition, the old queued slot becomes the reader.
 wire [1:0] next_slot=acquire ? (2'd3-ws-qs) : free_slot;
 assign rd_addr={4'b0,rs,ri,4'b0}; // 4 MiB per frame slot, 12 MiB total
 assign rd_v=reading && !wait_rd && !have_word;
 assign out_valid=reading && have_word;
 assign out_pixel=word[31:0];
 assign out_sof=ri==0 && sub==0;
 assign out_eol=rx==W-1;
 always @(posedge clk) begin
  if(!rst_n) begin
    state<=WAIT_SOF; ws<=0; rs<=0; qs<=0; q_valid<=0;
    wr_v<=0; wr_last<=0; wr_addr<=0; wr_data<=0;
    x<=0; wi<=0; pack<=0; bad<=0; missed_sof<=0; dropped<=0; committed<=0;
    reading<=0; wait_rd<=0; have_word<=0; read_errors<=0; rx<=0; ri<=0; sub<=0;
    out_fid<=0; out_epoch<=0; out_flags<=0;
  end else begin
    if(valid && sof && state!=WAIT_SOF) missed_sof<=missed_sof+1'b1;
    if(wr_v && wr_ready) wr_v<=0;
    case(state)
      WAIT_SOF: if(valid && sof) begin
        wf<=fid; we<=epoch; wf_flags<=flags;
        x<=1; wi<=0; pack<={pixel,64'd0}; bad<=poison || eol; state<=CAP;
      end
      CAP: begin
        if(poison) bad<=1;
        if(valid) begin
          if(sof || eol!=(x==W-1) || fid!=wf || epoch!=we || flags!=wf_flags ||
             (x[1:0]==3 && wr_v && !wr_ready)) begin
            bad<=1; state<=ABORT_FRAME;
          end else begin
            x<=(x==W-1) ? 0 : x+1'b1;
            pack<={pixel,pack[95:32]};
            if(x[1:0]==3) begin
              wr_addr<={4'b0,ws,wi,4'b0}; wr_data<={pixel,pack}; wr_v<=1;
              wr_last<=wi==BEATS-1; wi<=wi+1'b1;
              if(wi==BEATS-1) state<=FENCE;
            end
          end
        end
      end
      ABORT_FRAME: if(!wr_v || wr_ready) begin
        wr_v<=1; wr_last<=1; wr_addr<={4'b0,ws,22'd0}; wr_data<=0; state<=FENCE;
      end
      FENCE: if(wr_done) begin
        state<=WAIT_SOF;
        if(!commit) dropped<=dropped+1'b1;
        else begin
          committed<=committed+1'b1;
          if(q_valid && !acquire) dropped<=dropped+1'b1;
          qs<=ws; qf<=wf; qe<=we; qflags<=wf_flags; ws<=next_slot;
        end
      end
    endcase
    if(acquire) begin
      reading<=1; rs<=qs; out_fid<=qf; out_epoch<=qe; out_flags<=qflags;
      ri<=0; sub<=0; rx<=0;
    end
    if(acquire || commit) q_valid<=commit;
    if(rd_v && rd_ready) wait_rd<=1;
    if(wait_rd && rd_done) begin
      wait_rd<=0;
      if(rd_error) begin reading<=0; read_errors<=read_errors+1'b1; end
      else begin word<=rd_data; have_word<=1; end
    end
    if(pop) begin
      rx<=out_eol ? 0 : rx+1'b1;
      word<=word>>32; sub<=sub+1'b1;
      if(sub==3) begin
        have_word<=0; ri<=ri+1'b1;
        if(ri==BEATS-1) reading<=0;
      end
    end
  end
 end
endmodule
