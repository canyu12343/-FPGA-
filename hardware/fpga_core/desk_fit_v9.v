// VGA desk in rectified Q6, same-frame fit on 48 trusted grid observations.
// No scene prior, Z, target dimensions or previous-frame state are inputs.
// The plane is (gx*x + gy*y + c + 128) >>> 8 in Q6 codes, c = cp8*32.
// For a missing estimate the score is zero, and all coordinates are ignored.
module desk_fit_v9(
    input wire clk,input wire rst_n,input wire fire,input wire first,
    input wire [9:0] x,input wire [8:0] y,
    input wire [12:0] q, // zero means unreliable
    output reg fitted,output reg available,
    output reg signed [15:0] gx,gy,
    output reg signed [23:0] cp8,
    output reg [7:0] score,output reg [5:0] code,output reg [5:0] inliers
);
    localparam IDLE=0,GET_O=1,GET_H=2,GET_V=3,CALC=4,BASE=5,INIT=6,
               SAMPLE=7,TEST=8,FINISH=9;
    reg [3:0] state;
    reg [5:0] k,idx;
    reg [12:0] a,b,d;
    // 8 columns = 96..544, 6 rows = 32..352, step 64.
    wire capture=fire && x[5:0]==6'd32 && y[5:0]==6'd32 &&
                    x>=10'd96 && x<=10'd544 && y<=9'd352;
    wire [3:0] column=x[9:6]-1'b1;
    wire [5:0] wa={y[8:6],column[2:0]};
    wire [2:0] top={1'b0,k[5:4]},bot={2'b10,k[4]};
    wire [2:0] ox={k[0],k[3:2]},oy=k[1]?bot:top;
    wire [5:0] address=state==GET_O?{oy,ox}:
                     state==GET_H?{oy,~ox[2],ox[1:0]}:
                     state==GET_V?{k[1]?top:bot,ox}:idx;
    (* syn_ramstyle="registers" *) reg [12:0] grid[0:47];
    always @(posedge clk) if(capture)grid[wa] <= (q>=13'd128) ? q : 13'd0;
    wire [12:0] sample=grid[address];

    reg signed [15:0] dx,dy;
    reg signed [23:0] base8,row8,point8;
    wire signed [15:0] aa=$signed({3'd0,a}),bb=$signed({3'd0,b}),dd=$signed({3'd0,d});
    wire signed [23:0] sx={{8{dx[15]}},dx},sy={{8{dy[15]}},dy};
    wire signed [23:0] xx=$signed({19'd0,ox,1'b0})+24'sd3;
    wire signed [23:0] yy=$signed({19'd0,oy,1'b0})+24'sd1;
    wire signed [23:0] ctr=((base8<<<1)+20*sx+15*sy+8)>>>4;
    wire signed [23:0] ax=sx<0?-sx:sx;
    wire plausible=(a!=0)&&(b!=0)&&(d!=0)&&(ctr>=128)&&(ctr<=6080)&&
                    (sy>0)&&(ctr<=(sy<<<4))&&(sy<12*ctr)&&((ax<<<1)<=sy);
    reg valid_plane;
    reg [5:0] tol;
    wire signed [23:0] diff=((point8+24'sd4)>>>3)-$signed({11'b0,sample});
    wire [23:0] adiff=(diff<0)?-diff:diff;
    wire inside_plane=sample!=0 && adiff<{18'd0,tol};
    wire [2:0] vote=3'd1+((adiff<<1)<{18'd0,tol})+((adiff<<2)<{18'd0,tol});
    reg [5:0] total,nl,nr,nb,nu;
    reg [7:0] votes;
    wire qualified=valid_plane && total>=18 && nl>=4 && nr>=4 && nb>=6 && nu>=3;
    // Score at most (32+16*2)*3 = 192. A tie favours the first hypothesis.
    always @(posedge clk)begin
        if(!rst_n || (fire && first))begin
            fitted<=0;available<=0;gx<=0;gy<=0;cp8<=0;score<=0;code<=0;inliers<=0;
            k<=0;idx<=0;state<=IDLE;
            a<=0;b<=0;d<=0;dx<=0;dy<=0;base8<=0;row8<=0;point8<=0;
            valid_plane<=0;tol<=0;votes<=0;total<=0;nl<=0;nr<=0;nb<=0;nu<=0;
        end else begin
            fitted<=0;
            case(state)
            IDLE: if(capture && wa==47)begin k<=0;state<=GET_O;end
            GET_O:begin a<=sample;state<=GET_H;end
            GET_H:begin b<=sample;state<=GET_V;end
            GET_V:begin d<=sample;state<=CALC;end
            CALC:begin
                dx<=k[0]?aa-bb:bb-aa;
                dy<=(k[1]?aa-dd:dd-aa)<<<k[5];
                state<=BASE;
            end
            BASE:begin
                base8<=($signed({11'd0,a})<<<3)-xx*sx-yy*sy;
                state<=INIT;
            end
            INIT:begin
                valid_plane<=plausible;
                row8<=base8+3*sx+sy;
                point8<=base8+3*sx+sy;
                tol<=dy<512?6'd8:dy>=3072?6'd48:dy[11:6];
                votes<=0;total<=0;nl<=0;nr<=0;nb<=0;nu<=0;idx<=0;
                state<=SAMPLE;
            end
            SAMPLE:begin
                if(inside_plane)begin
                    total<=total+1'b1;
                    if(idx[2:0]<3)nl<=nl+1'b1;
                    if(idx[2:0]>=4)nr<=nr+1'b1;
                    if(idx>=32)nb<=nb+1'b1;
                    if(idx<24)nu<=nu+1'b1;
                    votes<=votes+(idx>=32?{vote,1'b0}:{1'b0,vote});
                end
                if(idx[2:0]==7)begin
                    row8<=row8+(sy<<<1);
                    point8<=row8+(sy<<<1);
                end else point8<=point8+(sx<<<1);
                if(idx==47)state<=TEST;
                else idx<=idx+1'b1;
            end
            TEST:begin
                if(qualified && votes>score)begin
                    code<=k;score<=votes;gx<=dx;gy<=dy;cp8<=base8;
                    inliers<=total;available<=1;
                end
                if(k==63)state<=FINISH;
                else begin k<=k+1'b1;state<=GET_O;end
            end
            FINISH:begin fitted<=1;state<=IDLE;end
            default:state<=IDLE;
            endcase
        end
    end
endmodule
