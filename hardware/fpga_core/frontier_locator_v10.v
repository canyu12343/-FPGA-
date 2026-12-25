// One-pixel-per-cycle exact 4-connected component front end. Same top-four
// metric interface as ccl_3d_locator. The caller must still enforce calibration
// and must not present a new SOF before out_valid. All values latched at SOF.
// Uses the legacy in_disp_q4 port name. FB must have the same Q as disparity.
module frontier_locator_v10 #(
    parameter IMG_W         = 640,
    parameter IMG_H         = 480,
    parameter FX_INT        = 586,
    parameter FY_INT        = 586,
    parameter CX_INT        = 320,
    parameter CY_INT        = 240,
    parameter FB_MM_Q4        = 281280,
    parameter USE_PLANE_SUB   = 0,
    parameter USE_EXTERNAL_FG = 0
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire        in_valid,
    input  wire        in_sof,
    input  wire        in_eol,
    input  wire [15:0] in_disp_q4,
    input  wire        in_fg,

    input  wire [15:0] cfg_d_min_q4,
    input  wire [15:0] cfg_d_max_q4,
    input  wire [15:0] cfg_min_area,
    input  wire        cfg_iir_en,

    input  wire               cfg_plane_en,
    input  wire signed [23:0] cfg_plane_a_q16,
    input  wire signed [23:0] cfg_plane_b_q16,
    input  wire signed [31:0] cfg_plane_c_q16,
    input  wire [15:0]        cfg_plane_margin_q4,

    output reg         out_valid,
    output wire         out_found,
    output wire  [11:0] out_x0,
    output wire  [11:0] out_y0,
    output wire  [11:0] out_x1,
    output wire  [11:0] out_y1,
    output wire  [19:0] out_area,
    output wire  signed [31:0] out_x_mm,
    output wire  signed [31:0] out_y_mm,
    output wire  signed [31:0] out_z_mm,

    output reg  [3:0]   out_obj_valid,
    output reg  [47:0]  out_obj_x0,
    output reg  [47:0]  out_obj_y0,
    output reg  [47:0]  out_obj_x1,
    output reg  [47:0]  out_obj_y1,
    output reg  [79:0]  out_obj_area,
    output reg  [127:0] out_obj_x_mm,
    output reg  [127:0] out_obj_y_mm,
    output reg  [127:0] out_obj_z_mm,
    output wire          out_lbl_overflow,
    output reg          out_frame_invalid,
    output reg  [3:0]   out_err_flags,
    output reg  [19:0]  out_fg_pix_cnt,
    output wire         out_ccl_done,
    output wire         out_frame_error,
    output wire         out_result_valid
,
    output reg [19:0] out_components,
    output reg [31:0] out_stat_crc
);
    assign out_ccl_done=out_valid;
    assign out_result_valid=out_valid && !out_frame_invalid;
    assign out_frame_error=out_frame_invalid;
    assign out_lbl_overflow=1'b0; // no monotonic frame label counter
    assign out_found=out_obj_valid[0];
    assign out_x0=out_obj_x0[11:0];
    assign out_y0=out_obj_y0[11:0];
    assign out_x1=out_obj_x1[11:0];
    assign out_y1=out_obj_y1[11:0];
    assign out_area=out_obj_area[19:0];
    assign out_x_mm=out_obj_x_mm[31:0];
    assign out_y_mm=out_obj_y_mm[31:0];
    assign out_z_mm=out_obj_z_mm[31:0];

    localparam [2:0] IDLE=0,FETCH=1,LOAD=2,DIVIDE=3,RESULT=4,POST=5;
    reg [2:0] state;
    wire take=in_valid && state==IDLE;
    wire start=take && in_sof;
    reg [15:0] lo,hi,margin;
    reg plane,history;
    reg signed [31:0] a,b,base,position;
    wire signed [31:0] row0=start ? cfg_plane_c_q16:base;
    wire signed [31:0] here=start ? cfg_plane_c_q16:position;
    wire signed [31:0] da=start ? {{8{cfg_plane_a_q16[23]}},cfg_plane_a_q16}:a;
    wire signed [31:0] db=start ? {{8{cfg_plane_b_q16[23]}},cfg_plane_b_q16}:b;
    always @(posedge clk)begin
        if(!rst_n)begin
            lo<=0;hi<=0;margin<=0;plane<=0;history<=0;
            a<=0;b<=0;base<=0;position<=0;
        end else if(take)begin
            if(start)begin
                lo<=cfg_d_min_q4;hi<=cfg_d_max_q4;plane<=cfg_plane_en;
                margin<=cfg_plane_margin_q4;history<=cfg_iir_en;
                a<=da;b<=db;
            end
            base<=in_eol ? row0+db:row0;
            position<=in_eol ? row0+db:here+da;
        end
    end
    wire signed [31:0] rounded=here+32'sd2048;
    wire signed [20:0] threshold=$signed({rounded[31],rounded[31:12]})+
                                $signed({5'd0,start ? cfg_plane_margin_q4:margin});
    wire [15:0] clipped=threshold<0 ? 0:threshold>65534 ? 16'd65534:threshold[15:0];
    wire use_plane=USE_PLANE_SUB!=0 && (start ? cfg_plane_en:plane);
    wire [15:0] floor_q=use_plane ? clipped:(start ? cfg_d_min_q4:lo);
    wire [15:0] ceiling_q=start ? cfg_d_max_q4:hi;
    wire eligible=(in_disp_q4!=16'hffff) &&
        (USE_EXTERNAL_FG!=0 ? in_fg:(in_disp_q4>=floor_q && in_disp_q4<=ceiling_q));

    wire completed,invalid;
    wire [19:0] population,count;
    wire [719:0] list;
    frontier_ccl_v10 #(.W(IMG_W),.H(IMG_H)) scan(
        .clk(clk),.rst_n(rst_n),.v(take),.sof(in_sof),.eol(in_eol),
        .fg(eligible),.q(in_disp_q4),.min_area(cfg_min_area),
        .done(completed),.invalid(invalid),.population(population),
        .components(count),.best(list),.closing(),.closed_blob());

    // A CRC of the unrounded four 180-bit records permits a PC-side
    // independent flood-fill check without transmitting or storing a mask.
    // 90 bytes, LSB first, unused ranks zero, conventional reflected CRC32.
    reg [719:0] bits;
    reg [9:0] remaining;
    reg [31:0] checksum;
    always @(posedge clk)begin
        if(!rst_n)begin remaining<=0;checksum<=0;end
        else if(completed)begin
            bits<=list;remaining<=720;checksum<=32'hffffffff;
        end else if(remaining!=0)begin
            bits<={1'b0,bits[719:1]};
            remaining<=remaining-1'b1;
            checksum<={1'b0,checksum[31:1]} ^ ((checksum[0]^bits[0]) ? 32'hedb88320:32'd0);
        end
    end

    function signed [31:0] blend;
        input signed [31:0] old_value,new_value;
        reg signed [33:0] z;
        begin
            z=($signed({{2{old_value[31]}},old_value}) <<< 1)+old_value+new_value;
            blend=z[33:2];
        end
    endfunction
    reg [1:0] slot;
    reg [2:0] operation;
    reg [179:0] record;
    wire [179:0] selected=slot==0 ? list[179:0]:slot==1 ? list[359:180]:
                          slot==2 ? list[539:360]:list[719:540];
    reg [55:0] quotient;
    reg [35:0] denominator,remainder;
    reg [5:0] steps;
    wire [36:0] diff={remainder,quotient[55]}-{1'b0,denominator};
    reg [11:0] dx,dy;
    reg sign_x,sign_y;
    reg [31:0] zval;
    reg signed [31:0] xval;
    wire signed [31:0] yval=sign_y ? -$signed(quotient[31:0]):$signed(quotient[31:0]);
    reg failed;
    reg [3:0] hits,prior;
    reg [47:0] x0,y0,x1,y1;
    reg [79:0] size;
    reg [127:0] xs,ys,zs,px,py,pz;
    wire [6:0] pos={slot,5'b0};
    wire [5:0] box=slot*12;
    wire [6:0] ar=slot*20;
    wire smooth=prior[slot] && history;
    wire signed [31:0] oldx=px[pos+:32],oldy=py[pos+:32],oldz=pz[pos+:32];
    wire bad=failed || in_valid;

    always @(posedge clk)begin
        if(!rst_n)begin
            state<=IDLE;slot<=0;failed<=0;operation<=0;record<=0;
            quotient<=0;denominator<=0;remainder<=0;steps<=0;
            dx<=0;dy<=0;sign_x<=0;sign_y<=0;zval<=0;xval<=0;
            hits<=0;prior<=0;px<=0;py<=0;pz<=0;
            x0<=0;y0<=0;x1<=0;y1<=0;size<=0;xs<=0;ys<=0;zs<=0;
            out_valid<=0;out_frame_invalid<=0;out_fg_pix_cnt<=0;out_err_flags<=0;
            out_components<=0;out_stat_crc<=0;
            out_obj_valid<=0;out_obj_x0<=0;out_obj_y0<=0;out_obj_x1<=0;out_obj_y1<=0;
            out_obj_area<=0;out_obj_x_mm<=0;out_obj_y_mm<=0;out_obj_z_mm<=0;
        end else begin
            out_valid<=0;
            if(state!=IDLE && in_valid)failed<=1;
            case(state)
                IDLE: if(completed)begin
                    slot<=0;hits<=0;xs<=0;ys<=0;zs<=0;
                    x0<=0;y0<=0;x1<=0;y1<=0;size<=0;
                    failed<=invalid || in_valid;state<=FETCH;
                end
                FETCH:begin
                    if(selected[119:100]==0 || failed)state<=POST;
                    else if(selected[35:0]==0 || FX_INT<=0 || FY_INT<=0 || FB_MM_Q4<=0)begin
                        state<=POST;failed<=1;
                    end else begin
                        record<=selected;operation<=0;state<=LOAD;
                    end
                end
                LOAD:begin
                    steps<=56;remainder<=0;state<=DIVIDE;
                    case(operation)
                        0:begin quotient<={24'd0,record[99:68]};denominator<={16'd0,record[119:100]};end
                        1:begin quotient<={24'd0,record[67:36]};denominator<={16'd0,record[119:100]};end
                        2:begin quotient<=FB_MM_Q4[31:0]*record[119:100];denominator<=record[35:0];end
                        3:begin quotient<=dx*zval;denominator<={4'd0,FX_INT[31:0]};end
                        4:begin quotient<=dy*zval;denominator<={4'd0,FY_INT[31:0]};end
                        default:begin failed<=1;state<=POST;end
                    endcase
                end
                DIVIDE:begin
                    quotient<={quotient[54:0],!diff[36]};
                    remainder<=diff[36] ? {remainder[34:0],quotient[55]}:diff[35:0];
                    steps<=steps-1'b1;
                    if(steps==1)state<=RESULT;
                end
                RESULT:begin
                    state<=LOAD;
                    operation<=operation+1'b1;
                    if(|quotient[55:31])begin state<=POST;failed<=1;end
                    else case(operation)
                        0:begin
                            sign_x<=quotient[11:0]<CX_INT[11:0];
                            dx<=quotient[11:0]<CX_INT[11:0] ? CX_INT[11:0]-quotient[11:0]:quotient[11:0]-CX_INT[11:0];
                        end
                        1:begin
                            sign_y<=quotient[11:0]<CY_INT[11:0];
                            dy<=quotient[11:0]<CY_INT[11:0] ? CY_INT[11:0]-quotient[11:0]:quotient[11:0]-CY_INT[11:0];
                        end
                        2:zval<=quotient[31:0];
                        3:xval<=sign_x ? -$signed(quotient[31:0]):$signed(quotient[31:0]);
                        4:begin
                            hits[slot]<=1;
                            x0[box+:12]<=record[167:156];y0[box+:12]<=record[155:144];
                            x1[box+:12]<=record[143:132];y1[box+:12]<=record[131:120];
                            size[ar+:20]<=record[119:100];
                            xs[pos+:32]<=smooth ? blend(oldx,xval):xval;
                            ys[pos+:32]<=smooth ? blend(oldy,yval):yval;
                            zs[pos+:32]<=smooth ? blend(oldz,$signed(zval)):zval;
                            if(slot==3)state<=POST;
                            else begin slot<=slot+1'b1;state<=FETCH;end
                        end
                        default:begin state<=POST;failed<=1;end
                    endcase
                end
                POST:if(!remaining)begin
                    out_valid<=1;out_fg_pix_cnt<=population;
                    out_components<=bad ? 20'd0:count;
                    out_stat_crc<=bad ? 32'd0:~checksum;
                    out_frame_invalid<=bad;
                    out_err_flags<=bad ? 4'b1000:4'd0;
                    out_obj_valid<=bad ? 4'd0:hits;
                    out_obj_x0<=bad ? 48'd0:x0;out_obj_y0<=bad ? 48'd0:y0;
                    out_obj_x1<=bad ? 48'd0:x1;out_obj_y1<=bad ? 48'd0:y1;
                    out_obj_area<=bad ? 80'd0:size;
                    out_obj_x_mm<=bad ? 128'd0:xs;
                    out_obj_y_mm<=bad ? 128'd0:ys;
                    out_obj_z_mm<=bad ? 128'd0:zs;
                    if(!bad)begin
                        prior<=hits;px<=xs;py<=ys;pz<=zs;
                    end
                    state<=IDLE;
                end
                default:begin state<=IDLE;failed<=1;end
            endcase
        end
    end
endmodule
