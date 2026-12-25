// Retain the unrectified, eye-ordered input of the exact frame being matched.
// Read in raster order, not at remap coordinates. One raw pair per Q6 result.
// A bounded FIFO and exact coordinate checks replace a guessed line delay.
// Production has many lines of pipeline latency. Any attempted read with
// fewer than two prefetched pixels while a writer runs fails closed.
module contest_join_v9 #(
    parameter integer W=640,H=480,AW=14
)(
    input wire clk,rst,launch,cancel,commit,
    input wire fire,raw_first,raw_eol,input wire [15:0] raw_pair,
    input wire valid,first,eol,
    output wire [15:0] joined,
    output wire error,output wire empty,output wire drained,
    output reg [AW:0] peak
);
    (* syn_ramstyle="block_ram" *) reg [15:0] store[0:(1<<AW)-1];
    reg [15:0] out;
    reg [AW-1:0] put,get;
    reg [AW:0] count;
    reg [9:0] ix,iy,ox,oy;
    reg active,fault;
    wire full=count[AW];
    assign empty=count==0;
    assign joined=out;
    wire read_fault=valid && (empty || (count==1 && fire) || !active || oy>=H ||
                      first!=(ox==0 && oy==0) || eol!=(ox==W-1));
    wire write_fault=fire && (full || !active || iy>=H ||
                      raw_first!=(ix==0 && iy==0) || raw_eol!=(ix==W-1));
    wire protocol=read_fault || write_fault;
    // fire itself depends on the board's abort request. Register faults
    // and test the complete counts before accepting the terminal block.
    assign error=active && fault;
    assign drained=active && !fault && empty && iy==H && oy==H && ix==0 && ox==0;
    wire push=active && fire && !full;
    wire pop=active && valid && !empty;
    wire [AW-1:0] next_get=get+pop;
    always @(posedge clk)begin
        if(push)store[put]<=raw_pair;
        out<=store[next_get];
    end
    always @(posedge clk)begin
        if(rst || cancel || commit || launch)begin
            active<=launch && !rst && !cancel && !commit;
            put<=0;get<=0;count<=0;ix<=0;iy<=0;ox<=0;oy<=0;
            fault<=launch && (fire || valid);
            if(rst)peak<=0;
        end else if(active)begin
            if(protocol)fault<=1;
            if(count>peak)peak<=count;
            case({push,pop})
                2'b10:count<=count+1'b1;
                2'b01:count<=count-1'b1;
                default: ;
            endcase
            if(push)begin
                put<=put+1'b1;
                if(raw_eol)begin ix<=0;iy<=iy+1'b1;end else ix<=ix+1'b1;
            end
            if(pop)begin
                get<=next_get;
                if(eol)begin ox<=0;oy<=oy+1'b1;end else ox<=ox+1'b1;
            end
        end
    end
endmodule
