// Generate proposals only. Pixel association and final measurement require
// independent full-resolution evidence. Tile (x,y) belongs to the CCL at
// address (x+1,y+1). No unspecified line contents influence the first border.
module tile_regions_v10 #(
    parameter IMG_W=1280
)(
    input wire clk,rst_n,
    input wire valid,sof,eol,
    input wire [8:0] col,row,
    input wire [6:0] count,
    input wire [18:0] total,
    input wire signed [8:0] score,
    input wire signed [14:0] delta,
    input wire [7:0] width,
    output reg out_valid,out_sof,out_eol,out_hit,
    output reg [15:0] out_q
);
    localparam NC=IMG_W/8;
    // Exact rounded mean of trusted codes. Denominator 16..64 only.
    // ceil(2^19/n) can overestimate floor((S+n/2)/n) by at most one,
    // since S+n/2 <= 393184 < 2^19. One product comparison corrects it.
    reg [15:0] inv;
    reg [18:0] numerator;
    reg [34:0] product;
    reg [19:0] check;
    reg [12:0] guess;
    reg [15:0] mean;
    reg [4:0] v;
    reg [6:0] rc;
    reg [8:0] x,y;
    reg signed [8:0] gain;
    reg signed [14:0] luminance;
    reg [7:0] radius;
    reg first,last;
    // A tile never arrives faster than once in eight clocks.
    always @(posedge clk) begin
        if (!rst_n) v<=5'd0;
        else v<={v[3:0],valid};
        if (valid) begin
            case (count)
                7'd16: inv<=16'd32768;
                7'd17: inv<=16'd30841;
                7'd18: inv<=16'd29128;
                7'd19: inv<=16'd27595;
                7'd20: inv<=16'd26215;
                7'd21: inv<=16'd24967;
                7'd22: inv<=16'd23832;
                7'd23: inv<=16'd22796;
                7'd24: inv<=16'd21846;
                7'd25: inv<=16'd20972;
                7'd26: inv<=16'd20165;
                7'd27: inv<=16'd19419;
                7'd28: inv<=16'd18725;
                7'd29: inv<=16'd18079;
                7'd30: inv<=16'd17477;
                7'd31: inv<=16'd16913;
                7'd32: inv<=16'd16384;
                7'd33: inv<=16'd15888;
                7'd34: inv<=16'd15421;
                7'd35: inv<=16'd14980;
                7'd36: inv<=16'd14564;
                7'd37: inv<=16'd14170;
                7'd38: inv<=16'd13798;
                7'd39: inv<=16'd13444;
                7'd40: inv<=16'd13108;
                7'd41: inv<=16'd12788;
                7'd42: inv<=16'd12484;
                7'd43: inv<=16'd12193;
                7'd44: inv<=16'd11916;
                7'd45: inv<=16'd11651;
                7'd46: inv<=16'd11398;
                7'd47: inv<=16'd11156;
                7'd48: inv<=16'd10923;
                7'd49: inv<=16'd10700;
                7'd50: inv<=16'd10486;
                7'd51: inv<=16'd10281;
                7'd52: inv<=16'd10083;
                7'd53: inv<=16'd9893;
                7'd54: inv<=16'd9710;
                7'd55: inv<=16'd9533;
                7'd56: inv<=16'd9363;
                7'd57: inv<=16'd9199;
                7'd58: inv<=16'd9040;
                7'd59: inv<=16'd8887;
                7'd60: inv<=16'd8739;
                7'd61: inv<=16'd8595;
                7'd62: inv<=16'd8457;
                7'd63: inv<=16'd8323;
                7'd64: inv<=16'd8192;
                default: inv<=16'd0;
            endcase
            numerator<=total+{13'd0,count[6:1]};
            rc<=count; x<=col; y<=row; gain<=score; luminance<=delta;
            radius<=width; first<=sof; last<=eol;
        end
        if (v[0]) product<=numerator*inv;
        if (v[1]) begin
            guess<=product[31:19];
            check<=product[31:19]*rc;
        end
        if (v[2]) mean<=rc<16 ? 16'hffff : {3'd0,guess}-{15'd0,(check>{1'b0,numerator})};
    end

    // Paired rows of signed scores, luminance and rounded mean Q6.
    // 40 bits per entry per row. Addressed by tile, not pixel.
    (* syn_ramstyle = "block_ram" *) reg [79:0] hist [0:NC-1];
    reg [79:0] history;
    wire signed [8:0] g1=$signed(history[39:31]);
    wire signed [8:0] g2=$signed(history[79:71]);
    wire signed [14:0] l1=$signed(history[30:16]);
    wire signed [14:0] l2=$signed(history[70:56]);
    always @(posedge clk) begin
        if (v[3]) history<=hist[x];
        if (v[4]) hist[x]<={history[39:0],gain,luminance,mean};
    end
    // Column totals, then three adjacent columns. The BRAM address changes
    // on a tile step only. Never shift on an idle cycle.
    reg signed [9:0] sg0,sg1;
    reg signed [16:0] sl0,sl1;
    reg signed [14:0] lc;
    reg [15:0] qc;
    wire signed [9:0] sg=$signed({gain[8],gain})+$signed({g1[8],g1})+$signed({g2[8],g2});
    wire signed [16:0] sl=$signed({{2{luminance[14]}},luminance})+
                          $signed({{2{l1[14]}},l1})+$signed({{2{l2[14]}},l2});
    reg signed [11:0] votes;
    reg signed [18:0] light;
    reg signed [14:0] center;
    reg signed [19:0] wide_limit;
    reg signed [14:0] local_limit;
    reg [15:0] code;
    reg enable, s0,e0,d0;
    reg s1,e1,d1, bright,dark, pass;
    reg [15:0] dcode;
    always @(posedge clk) begin
        if (!rst_n) begin
            d0<=0; d1<=0; out_valid<=0;
            out_sof<=0; out_eol<=0; out_q<=16'hffff; out_hit<=0;
        end else begin
            d0<=v[4];
            if (v[4]) begin
                sg0<=sg; sg1<=sg0; sl0<=sl; sl1<=sl0;
                lc<=l1; qc<=history[15:0];
                votes<=$signed({{2{sg[9]}},sg})+$signed({{2{sg0[9]}},sg0})+$signed({{2{sg1[9]}},sg1});
                light<=$signed({{2{sl[16]}},sl})+$signed({{2{sl0[16]}},sl0})+$signed({{2{sl1[16]}},sl1});
                center<=lc; code<=qc;
                enable<=x>=2 && y>=2;
                // 9 tiles * 64 pixels * 2 spreads.
                wide_limit<=$signed({2'd0,radius,10'd0})+$signed({5'd0,radius,7'd0});
                local_limit<=$signed({1'b0,radius,6'd0});
                s0<=first; e0<=last;
            end
            d1<=d0;
            if (d0) begin
                s1<=s0; e1<=e0;
                bright<=center>=local_limit && light>=wide_limit;
                dark<=center<=-local_limit && light<=-wide_limit;
                pass<=enable && code!=16'hffff && votes>=12'sd48;
                dcode<=enable ? code : 16'hffff;
            end
            out_valid<=d1;
            if (d1) begin
                out_sof<=s1; out_eol<=e1; out_q<=dcode;
                out_hit<=pass && (bright || dark);
            end
        end
    end
endmodule
