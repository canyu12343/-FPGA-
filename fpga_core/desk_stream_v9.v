// VGA Q6 -> same-frame 320x240 CCL input. Sample centres (2*u+1,2*v+1).
// A topology-only pixel uses foreground=1 with disparity=0. It can bridge
// neighbouring samples but contributes no area or moments in desk_ccl_v9.
// Do not connect this stream to the unmodified unweighted CCL.
module desk_stream_v9 #(parameter integer VOTES=13)(
    input wire clk,input wire rst_n,
    input wire in_valid,in_sof,in_eol,
    input wire [15:0] in_q,input wire [7:0] in_conf,
    output reg out_valid,out_sof,out_eol,out_last,out_fg,
    output reg [15:0] out_q,
    output reg busy,output wire plane_ok,output reg [3:0] error,
    output wire [5:0] plane_code,output wire [7:0] plane_score
);
    wire start=in_valid && in_sof;
    reg [9:0] col;
    reg [8:0] row;
    reg receiving;
    wire take=in_valid && (start || receiving);
    wire [9:0] x=start?10'd0:col;
    wire [8:0] y=start?9'd0:row;
    wire bad_code=in_q>=16'd6144 && in_q!=16'hffff;
    wire [12:0] q=((in_conf&8'h12)==8'h02 && in_q<=16'd6080)?in_q[12:0]:13'd0;
    wire fitted;
    wire signed [15:0] gx,gy;
    wire signed [23:0] cp8;
    wire [5:0] inliers;
    desk_fit_v9 fit(
        .clk(clk),.rst_n(rst_n),.fire(take),.first(start),.x(x),.y(y),.q(q),
        .fitted(fitted),.available(plane_ok),.gx(gx),.gy(gy),.cp8(cp8),
        .score(plane_score),.code(plane_code),.inliers(inliers));

    // Four measured samples per memory word. The producer only increments
    // committed after the full word is written. The consumer can catch up
    // during line gaps and then waits without touching the next address.
    (* syn_ramstyle="block_ram" *) reg [51:0] words[0:19199];
    reg [38:0] pack3;
    wire odd=take && x[0] && y[0];
    wire push=odd && x[2:1]==3;
    reg [14:0] committed,pop;
    reg [1:0] part;
    reg emit,reading;
    reg [51:0] raw;
    wire fetch=reading && pop<committed && (!emit || part==3);
    always @(posedge clk)begin
        if(odd)pack3<={q,pack3[38:13]};
        if(push)words[committed]<={q,pack3};
        if(fetch)raw<=words[pop];
    end
    reg [12:0] disp;
    always @(*)case(part)
        0:disp=raw[12:0];1:disp=raw[25:13];2:disp=raw[38:26];default:disp=raw[51:39];
    endcase

    // The fitted frame is still arriving when replay begins. Its first
    // sample is at (1,1), subsequent columns and rows are spaced by two.
    reg [8:0] u;
    reg [7:0] v;
    reg signed [25:0] line,plane;
    wire signed [25:0] dx={{10{gx[15]}},gx},dy={{10{gy[15]}},gy};
    wire signed [25:0] c={{2{cp8[23]}},cp8}<<<5;
    wire signed [25:0] ctr=(c+320*dx+240*dy+128)>>>8;
    wire signed [25:0] estimate=(plane+26'sd128)>>>8;
    wire signed [25:0] delta=$signed({13'd0,disp})-estimate;
    reg signed [25:0] lo,hi;
    wire above=plane_ok && disp>=13'd254 && estimate>=26'sd16 && delta>lo && delta<hi;
    wire first=emit && u==0 && v==0;
    wire last=emit && u==319 && v==239;
    always @(posedge clk)begin
        if(!rst_n || start)begin
            col<=start?1:0;row<=0;receiving<=rst_n && start;
            committed<=0;pop<=0;part<=0;emit<=0;reading<=0;u<=0;v<=0;
            line<=0;plane<=0;lo<=0;hi<=0;
        end else begin
            if(take)begin
                if(col==639)begin
                    col<=0;
                    if(row==479)begin row<=0;receiving<=0;end
                    else row<=row+1'b1;
                end else col<=col+1'b1;
            end
            if(push)committed<=committed+1'b1;
            if(fitted)begin
                reading<=1;
                line<=c+dx+dy;plane<=c+dx+dy;
                lo<=dy<448?26'sd6:(dy>>>6);
                hi<=dy+(ctr>>>1);
            end
            if(fetch)begin
                emit<=1;
                pop<=pop+1'b1;
            end else if(emit && part==3)emit<=0;
            if(emit)begin
                part<=part+1'b1;
                if(u==319)begin
                    u<=0;v<=v+1'b1;
                    plane<=line+(dy<<<1);line<=line+(dy<<<1);
                    if(last)reading<=0;
                end else begin
                    u<=u+1'b1;plane<=plane+(dx<<<1);
                end
            end
        end
    end

    // The spatial operations determine connectivity only. Delay the raw
    // disparity independently and never give synthetic bridge pixels weight.
    wire [5:0] val,sof,eof,mask;
    assign val[0]=emit;assign sof[0]=first;assign eof[0]=last;assign mask[0]=above;
    genvar s;
    generate for(s=0;s<5;s=s+1)begin: filter
        localparam integer K=(s==1 || s==2)?3:5;
        localparam integer T=s==0?VOTES:s==1?9:s==4?25:1;
        desk_vote_v9 #(.K(K),.T(T)) vote(
            .clk(clk),.rst_n(rst_n && !start),
            .in_valid(val[s]),.in_first(sof[s]),.in_last(eof[s]),.in_value(mask[s]),
            .out_valid(val[s+1]),.out_first(sof[s+1]),.out_last(eof[s+1]),.out_value(mask[s+1]));
    end endgenerate
    (* syn_ramstyle="block_ram" *) reg [12:0] fifo[0:4095];
    reg [12:0] wr,rd;
    wire [12:0] level=wr-rd;
    reg [12:0] measured;
    reg [8:0] dst_col;
    always @(posedge clk)begin
        if(emit)fifo[wr[11:0]]<=above?disp:13'd0;
        if(val[5])measured<=fifo[rd[11:0]];
    end
    reg filtered_fg;
    always @(posedge clk)begin
        if(!rst_n || start)begin
            wr<=0;rd<=0;dst_col<=0;
            out_valid<=0;out_sof<=0;out_eol<=0;out_last<=0;filtered_fg<=0;
            busy<=rst_n && start;
            error<=rst_n?{1'b0,bad_code,in_eol,busy}:4'd0;
        end else begin
            if(emit)wr<=wr+1'b1;
            if(val[5])begin
                rd<=rd+1'b1;
                dst_col<=dst_col==319?0:dst_col+1'b1;
            end
            if(eof[5])busy<=0;
            if(in_valid && !receiving)error[0]<=1;
            if(take && in_eol!=(x==639))error[1]<=1;
            if(take && bad_code)error[2]<=1;
            if((val[5] && level==0) || (emit && level>=4096) ||
               (eof[5] && (level!=1 || dst_col!=319 || committed!=19200)))error[3]<=1;
            out_valid<=val[5];out_sof<=sof[5];out_last<=eof[5];
            out_eol<=val[5] && dst_col==319;
            filtered_fg<=val[5] && mask[5];
        end
    end
    always @(*)begin
        out_fg=filtered_fg;
        out_q=filtered_fg?{3'd0,measured}:16'hffff;
    end
endmodule
