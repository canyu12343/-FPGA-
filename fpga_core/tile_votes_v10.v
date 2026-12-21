// Optional 8x8 search-window front end, never an independent metric release.
// The raster comes from plane_gate_v5. Each admitted sample is measured Q6.
// All configuration fields are sampled with the plane-gate SOF, not EOL.
// Dimensions must be multiples of 8. Pixel stalls are allowed anywhere.
// Reset the pipeline on abort. The parent must wait for the last CCL credit.
module tile_votes_v10 #(
    parameter IMG_W = 1280,
    parameter IMG_H = 720
)(
    input wire clk, rst_n,
    input wire in_valid, in_sof, in_eol,
    input wire [15:0] in_q,
    input wire signed [15:0] in_res,
    input wire [7:0] in_conf, in_luma,
    input wire cfg_ok,
    input wire [15:0] cfg_min_q6, cfg_floor_q6, cfg_margin_q6,
    input wire [7:0] cfg_middle, cfg_width,
    output reg frame_error,
    output reg out_valid, out_sof, out_eol,
    output reg [8:0] out_col, out_row,
    output reg [6:0] out_count,
    output reg [18:0] out_total,
    output reg signed [8:0] out_score,
    output reg signed [14:0] out_delta,
    output reg [7:0] out_width
);
    localparam NC = IMG_W/8;
    localparam [11:0] LAST_X = IMG_W-1;
    localparam [11:0] LAST_Y = IMG_H-1;
    reg running;
    reg [11:0] cur_x,cur_y;
    wire [11:0] x = in_sof ? 12'd0 : cur_x;
    wire [11:0] y = in_sof ? 12'd0 : cur_y;
    reg [15:0] minimum, floor_q, margin;
    reg [7:0] middle, width;
    reg configured;
    wire valid_cfg = cfg_ok && cfg_width!=0 && cfg_margin_q6>0 &&
                     cfg_margin_q6<6144 && cfg_floor_q6>0 && cfg_floor_q6<6144 &&
                     cfg_min_q6>0 && cfg_min_q6<6144;
    // Keep the config-to-datapath path registered. All custom fields are
    // active by the time the first pixel enters the eligibility predicate.
    reg av, ar;
    reg [11:0] ax, ay;
    reg [15:0] aq;
    reg signed [15:0] ad;
    reg [7:0] al;
    always @(posedge clk) begin
        if (!rst_n) begin
            running<=0; cur_x<=0; cur_y<=0; frame_error<=0;
            av<=0; configured<=0; minimum<=0; floor_q<=0;
            middle<=0; margin<=0; width<=0;
        end else begin
            av<=in_valid && (running || in_sof);
            if (in_valid) begin
                if (in_sof) begin
                    minimum<=cfg_min_q6; floor_q<=cfg_floor_q6; margin<=cfg_margin_q6;
                    middle<=cfg_middle; width<=cfg_width; configured<=valid_cfg;
                    frame_error<=running || !valid_cfg || in_eol;
                    running<=1;
                end else if (!running || (in_eol!=(x==LAST_X))) frame_error<=1;
                if (x==LAST_X) begin
                    cur_x<=0; cur_y<=y+12'd1;
                    if (y==LAST_Y) running<=0;
                end else begin
                    cur_x<=x+12'd1; cur_y<=y;
                end
                ax<=x; ay<=y;
                ar<=((in_conf & 8'h12)==8'h02) && (in_q>0) && (in_q<6144);
                aq<=in_q; ad<=in_res; al<=in_luma;
            end
        end
    end

    wire signed [16:0] plane_code=$signed({1'b0,aq})-$signed({ad[15],ad});
    wire signed [16:0] full=$signed({1'b0,margin});
    wire signed [16:0] half_m=$signed({2'b00,margin[15:1]})+$signed({16'd0,margin[0]});
    wire signed [16:0] diff=$signed({ad[15],ad});
    reg bv, br;
    reg [11:0] bx,by;
    reg [12:0] bq;
    reg signed [8:0] bl;
    reg signed [2:0] bs;
    reg [7:0] bw;
    always @(posedge clk) begin
        if (!rst_n) bv<=0;
        else begin
            bv<=av;
            if (av) begin
                bx<=ax; by<=ay; bq<=aq[12:0]; bw<=width;
                bl<=$signed({1'b0,al})-$signed({1'b0,middle});
                br<=configured && ar && aq>=minimum && plane_code>=$signed({1'b0,floor_q});
                bs<=diff>=full ? 3'sd2 : diff>=half_m ? 3'sd1 :
                    diff<=-full ? -3'sd2 : diff<=-half_m ? -3'sd1 : 3'sd0;
            end
        end
    end

    // Counts 0..8, horizontal totals <= 49144, signed vote +/-16,
    // signed brightness residual +/-2040. Never truncate a valid operand.
    reg [3:0] hc;
    reg [15:0] hq;
    reg signed [5:0] hs;
    reg signed [11:0] hl;
    wire first_col=(bx[2:0]==0);
    wire [3:0] hc_n=(first_col ? 4'd0 : hc)+{3'b0,br};
    wire [15:0] hq_n=(first_col ? 16'd0 : hq)+(br ? {3'b0,bq} : 16'd0);
    wire signed [5:0] hs_n=(first_col ? 6'sd0 : hs)+(br ? $signed({{3{bs[2]}},bs}) : 6'sd0);
    wire signed [11:0] hl_n=(first_col ? 12'sd0 : hl)+$signed({{3{bl[8]}},bl});

    // One read and one delayed write per group. Row zero overwrites stale RAM.
    // The next visit to any address is at least IMG_W accepted samples later.
    (* syn_ramstyle = "block_ram" *) reg [49:0] mem [0:NC-1];
    reg [49:0] prior;
    reg rv;
    reg [8:0] col;
    reg [11:0] line;
    reg [7:0] rw;
    wire [8:0] address=bx[11:3];
    always @(posedge clk) begin
        if (!rst_n) rv<=0;
        else begin
            rv<=bv && (bx[2:0]==7);
            if (bv) begin
                hc<=hc_n; hq<=hq_n; hs<=hs_n; hl<=hl_n;
                if (bx[2:0]==7) begin
                    col<=address; line<=by; rw<=bw;
                end
            end
        end
    end
    // Widths after eight rows: 7 + 19 + 9 + 15 = 50.
    wire [49:0] old=(line[2:0]==0) ? 50'b0 : prior;
    wire [6:0] vc=old[49:43]+{3'b0,hc};
    wire [18:0] vq=old[42:24]+{3'b0,hq};
    wire signed [8:0] vs=$signed(old[23:15])+$signed({{3{hs[5]}},hs});
    wire signed [14:0] vl=$signed(old[14:0])+$signed({{3{hl[11]}},hl});
    always @(posedge clk) begin
        if (bv && bx[2:0]==7) prior<=mem[address];
        if (rv) mem[col]<={vc,vq,vs,vl};
    end
    always @(posedge clk) begin
        if (!rst_n) begin out_valid<=0; out_sof<=0; out_eol<=0; end
        else begin
            out_valid<=rv && line[2:0]==7;
            if (rv) begin
                out_sof<=line==7 && col==0;
                out_eol<=col==NC-1;
                out_col<=col; out_row<=line[11:3];
                out_count<=vc; out_total<=vq; out_score<=vs; out_delta<=vl; out_width<=rw;
            end
        end
    end
endmodule
