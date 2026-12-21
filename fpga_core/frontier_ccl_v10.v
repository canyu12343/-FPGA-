// Exact four-connected component accumulation for the non-stalling VGA pipeline.
// At most W adjacent pixels can still touch an unvisited pixel. A horizontal
// run starts at x, and no other start in that row has the same floor(x/2).
// Its slot uses one parity bit plus floor(x/2). Each contact moves ownership
// to the newest run. Rewrite aliases in the remaining W-pixel frontier.
// No frame-long label space, union FIFO, or pointer walk. See the independent
// flood-fill and raster tests before changing the ownership rule.
module frontier_ccl_v10 #(
    parameter integer W=640, H=480
)(
    input wire clk,rst_n,
    input wire v,sof,eol,fg,input wire [15:0] q,
    input wire [15:0] min_area,
    output reg done,invalid,
    output reg [19:0] population,components,
    output wire [719:0] best,
    output wire closing,
    output wire [179:0] closed_blob
);
    localparam integer XW=W<4 ? 1:$clog2((W+1)/2);
    localparam integer AW=XW+1;
    localparam [11:0] LAST_X=W-1,LAST_Y=H-1;
    reg active,flush,bad;
    reg [3:0] drain;
    reg [11:0] col,row;
    reg [19:0] cutoff;
    wire start=(!flush && drain==0 && v && sof);
    wire take=flush || (drain==0 && v && (active || start));
    wire [11:0] x=start ? 12'd0:col;
    wire [11:0] y=start ? 12'd0:row;
    wire last_x=x==LAST_X;
    wire is_fg=!flush && fg;
    reg prev_fg;
    reg [AW-1:0] cur;
    wire new_run=is_fg && (!prev_fg || x==0);
    wire [AW-1:0] dest=new_run ? {y[0],x[XW:1]}:cur;

    // A moved prefix can be the leftmost part of a disjoint fragment.
    // It may never retire the owner at the end of that earlier fragment.
    // Only the rightmost run keeps the 'owner' tag after an equivalence.
    reg [AW-1:0] label[0:W-1];
    reg [W-1:0] owner,live;
    wire [AW-1:0] up=label[0];
    wire valid_up=live[0] && y!=0;
    wire merge=valid_up && is_fg && up!=dest;
    wire retire=valid_up && !is_fg && owner[0] && (last_x || !live[1]);
    genvar j;
    generate for(j=0;j<W-1;j=j+1)begin: shift
        wire moved=merge && label[j+1]==up;
        always @(posedge clk) if(take)begin
            live[j]<=live[j+1];
            owner[j]<=!moved && owner[j+1];
            label[j]<=moved ? dest : label[j+1];
        end
    end endgenerate
    always @(posedge clk) if(take)begin
        live[W-1]<=is_fg;
        owner[W-1]<=is_fg;
        label[W-1]<=dest;
    end

    // One synchronous read and one write. Every consumed upper label has
    // a producer in this frame. An EOL-to-new-row bridge can read a slot
    // exactly when its final sum is written. Forward the whole record.
    (* syn_ramstyle="block_ram" *) reg [179:0] stats[0:(1<<AW)-1];
    reg [179:0] mem_q,acc;
    reg write_en,add_up,seed,close_en,forward;
    reg [11:0] ax,ay;
    reg [15:0] aq;
    reg [AW-1:0] addr;
    // Store first-x separately from xmin to break equal-area ties by first
    // raster pixel, including when runs reach farther left on later rows.
    // first-x | xmin | ymin | xmax | ymax | area | sumx | sumy | sumq
    //     12      12     12     12     12     20     32     32     36
    wire [179:0] other=forward ? acc:mem_q;
    wire [179:0] a=seed ? {ax,ax,ay,ax,ay,120'd0}:acc;
    wire [179:0] b=add_up ? other:180'd0;
    wire [11:0] lo_x=add_up && b[167:156]<a[167:156] ? b[167:156]:a[167:156];
    wire [11:0] hi_ab=b[143:132]>a[143:132] ? b[143:132]:a[143:132];
    wire [11:0] hi_x=ax>hi_ab ? ax:hi_ab;
    wire first_b=add_up && {b[155:144],b[179:168]}<{a[155:144],a[179:168]};
    wire [11:0] lo_y=first_b ? b[155:144]:a[155:144];
    wire [11:0] first_x=first_b ? b[179:168]:a[179:168];
    wire [19:0] area=a[119:100]+b[119:100]+20'd1;
    wire [31:0] sx=a[99:68]+b[99:68]+{20'd0,ax};
    wire [31:0] sy=a[67:36]+b[67:36]+{20'd0,ay};
    wire [35:0] sd=a[35:0]+b[35:0]+{20'd0,aq};
    wire [179:0] sum={first_x,lo_x,lo_y,hi_x,ay,area,sx,sy,sd};
    always @(posedge clk)begin
        if(write_en)begin
            stats[addr]<=sum;
            acc<=sum;
        end
        if(take && (merge || retire))mem_q<=stats[up];
    end
    always @(posedge clk)begin
        if(!rst_n)begin
            write_en<=0;close_en<=0;
            seed<=0;add_up<=0;forward<=0;
            addr<=0;ax<=0;ay<=0;aq<=0;
        end else begin
            write_en<=take && is_fg;
            close_en<=take && retire;
            if(take)begin
                seed<=new_run;add_up<=merge;
                forward<=write_en && up==addr;
                addr<=dest;ax<=x;ay<=y;aq<=q;
            end
        end
    end
    assign closing=close_en;
    assign closed_blob=other;
    reg [20:0] retired_pixels;
    always @(posedge clk)begin
        if(!rst_n || start)begin
            retired_pixels<=0;components<=0;
        end else if(close_en)begin
            retired_pixels<=retired_pixels+{1'b0,other[119:100]};
            components<=components+1'b1;
        end
    end

    // Each stage accepts one newly completed record per tick. The largest
    // record stays, the other advances. Clear only four small registers at SOF.
    reg [179:0] keep[0:3];
    wire [179:0] item[0:3];
    reg [179:0] send[0:3];
    assign item[0]=close_en && other[119:100]>=cutoff ? other:180'd0;
    generate for(j=0;j<4;j=j+1)begin: select
        if(j!=0)assign item[j]=send[j-1];
        wire [179:0] l=item[j],r=keep[j];
        wire better=(l[119:100]>r[119:100]) ||
                     (l[119:100]==r[119:100] && {l[155:144],l[179:168]}<{r[155:144],r[179:168]});
        always @(posedge clk)begin
            if(!rst_n || start)begin
                keep[j]<=0;send[j]<=0;
            end else begin
                if(better)keep[j]<=l;
                send[j]<=better ? r:l;
            end
        end
        assign best[180*j+:180]=keep[j];
    end endgenerate

    // Drain a virtual empty line to retire the last real row. A malformed
    // line or overlapping frame must never produce a valid list.
    always @(posedge clk)begin
        if(!rst_n)begin
            active<=0;flush<=0;drain<=0;prev_fg<=0;cur<=0;col<=0;row<=0;
            cutoff<=0;population<=0;bad<=0;done<=0;invalid<=0;
        end else begin
            done<=0;
            if(start)begin
                active<=1;bad<=active || (eol!=last_x);
                cutoff<={4'd0,min_area};
                population<={19'd0,is_fg};
                invalid<=0;
            end else begin
                if((v && (!active || flush || drain!=0)) ||
                   (take && !flush && eol!=last_x))bad<=1;
                if(take && is_fg)population<=population+1'b1;
            end
            if(take)begin
                prev_fg<=is_fg && !last_x;
                if(new_run)cur<=dest;
                col<=last_x ? 12'd0:x+1'b1;
                row<=last_x ? y+1'b1:y;
                if(last_x && flush)begin flush<=0;drain<=8;end
                else if(last_x && y==LAST_Y)begin active<=0;flush<=1;end
            end
            if(drain!=0)begin
                drain<=drain-1'b1;
                if(drain==1)begin
                    done<=1;
                    invalid<=bad || v || retired_pixels!={1'b0,population};
                end
            end
        end
    end
endmodule
