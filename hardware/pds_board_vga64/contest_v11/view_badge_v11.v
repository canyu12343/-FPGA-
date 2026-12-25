// In-bank overlay. A matching frame token transfers both the 320x240
// payload and the terminal candidate certificate. This is CCL position,
// never a measured package dimension. "RAW" remains the hardware vote.
module view_badge_v11(
    input wire clk,input wire publish,input wire [207:32] certificate,
    input wire pix,prst,select_bank,input wire [10:0] x,input wire [9:0] y,
    output reg overlay,output reg [23:0] ink
);
    // Data remain fixed until the reader returns the mailbox acknowledgement.
    // The independently synchronized token has three levels; data have two.
    reg [207:32] pending,active;
    (* syn_preserve=1 *) reg [207:32] pass1,pass2;
    always @(posedge clk)if(publish)pending<=certificate;
    always @(posedge pix)begin
        pass1<=pending;pass2<=pass1;
        if(prst)active<=0;
        else if(select_bank)active<=pass2;
    end
    wire [15:0] left=active[191:176],top=active[175:160];
    wire [15:0] right=active[159:144],bottom=active[143:128];
    wire signed [31:0] mm_x=active[127:96],mm_y=active[95:64],mm_z=active[63:32];
    wire x_neg=mm_x[31],y_neg=mm_y[31],z_neg=mm_z[31];
    reg has;
    // Double dabble in the first blank top row, before any glyph is drawn.
    // Signed checks precede truncation. Never wrap a distant ROI into range.
    function [15:0] rotate;
        input [15:0] previous;
        input bit_in;
        integer i;
        reg [15:0] p;
        begin
            p=previous;
            for(i=0;i<4;i=i+1)
                if(previous[4*i+:4]>=5)p[4*i+:4]=previous[4*i+:4]+4'd3;
            rotate={p[14:0],bit_in};
        end
    endfunction
    reg [13:0] x_mag,y_mag,z_mag;
    reg [15:0] x_bcd,y_bcd,z_bcd;
    always @(posedge pix)begin
        if(prst)begin
            has<=0;x_mag<=0;y_mag<=0;z_mag<=0;x_bcd<=0;y_bcd<=0;z_bcd<=0;
        end else if(y==1 && x==0)begin
            has<=active[207:204]==4'b1101 && left<=right && right<640 &&
                 top<=bottom && bottom<480 && mm_x>=-9999 && mm_x<=9999 &&
                 mm_y>=-9999 && mm_y<=9999 && mm_z>0 && mm_z<=9999;
            x_mag<=x_neg ? -mm_x[13:0]:mm_x[13:0];
            y_mag<=y_neg ? -mm_y[13:0]:mm_y[13:0];
            z_mag<=mm_z[13:0];
            x_bcd<=0;y_bcd<=0;z_bcd<=0;
        end else if(y==1 && x<=14)begin
            x_mag<={x_mag[12:0],1'b0};y_mag<={y_mag[12:0],1'b0};z_mag<={z_mag[12:0],1'b0};
            x_bcd<=rotate(x_bcd,x_mag[13]);y_bcd<=rotate(y_bcd,y_mag[13]);z_bcd<=rotate(z_bcd,z_mag[13]);
        end
    end

    function [34:0] glyph;
        input [7:0] code;
        begin
            case(code)
                "0":glyph=35'b01110_10001_10011_10101_11001_10001_01110;
                "1":glyph=35'b00100_01100_00100_00100_00100_00100_01110;
                "2":glyph=35'b01110_10001_00001_00010_00100_01000_11111;
                "3":glyph=35'b11110_00001_00001_01110_00001_00001_11110;
                "4":glyph=35'b00010_00110_01010_10010_11111_00010_00010;
                "5":glyph=35'b11111_10000_10000_11110_00001_00001_11110;
                "6":glyph=35'b01110_10000_10000_11110_10001_10001_01110;
                "7":glyph=35'b11111_00001_00010_00100_00100_01000_01000;
                "8":glyph=35'b01110_10001_10001_01110_10001_10001_01110;
                "9":glyph=35'b01110_10001_10001_01111_00001_00001_01110;
                "A":glyph=35'b01110_10001_10001_11111_10001_10001_10001;
                "C":glyph=35'b01110_10001_10000_10000_10000_10001_01110;
                "D":glyph=35'b11110_10001_10001_10001_10001_10001_11110;
                "E":glyph=35'b11111_10000_10000_11110_10000_10000_11111;
                "G":glyph=35'b01110_10001_10000_10111_10001_10001_01111;
                "I":glyph=35'b01110_00100_00100_00100_00100_00100_01110;
                "L":glyph=35'b10000_10000_10000_10000_10000_10000_11111;
                "M":glyph=35'b10001_11011_10101_10101_10001_10001_10001;
                "N":glyph=35'b10001_11001_11001_10101_10011_10011_10001;
                "O":glyph=35'b01110_10001_10001_10001_10001_10001_01110;
                "P":glyph=35'b11110_10001_10001_11110_10000_10000_10000;
                "Q":glyph=35'b01110_10001_10001_10001_10101_10010_01101;
                "R":glyph=35'b11110_10001_10001_11110_10100_10010_10001;
                "T":glyph=35'b11111_00100_00100_00100_00100_00100_00100;
                "W":glyph=35'b10001_10001_10001_10101_10101_11011_10001;
                "X":glyph=35'b10001_10001_01010_00100_01010_10001_10001;
                "Y":glyph=35'b10001_10001_01010_00100_00100_00100_00100;
                "Z":glyph=35'b11111_00001_00010_00100_01000_10000_11111;
                "+":glyph=35'b00000_00100_00100_11111_00100_00100_00000;
                "-":glyph=35'b00000_00000_00000_11111_00000_00000_00000;
                default:glyph=0;
            endcase
        end
    endfunction

    // 4x4 video pixels per dot. Cells are 32 pixels wide; the final 12
    // pixels are always blank. Use that interval to pipeline the next glyph.
    wire [5:0] next=x[10:5]+6'd1;
    reg [7:0] symbol;
    reg [34:0] pattern;
    reg [4:0] dots;
    always @(posedge pix)begin
        if(prst)begin symbol<=0;pattern<=0;dots<=0;end
        else begin
            if(x[4:0]==26)begin
                if(y<120)case(next)
                    6'd1:symbol<="P";
                    6'd2:symbol<="G";
                    6'd3:symbol<="2";
                    6'd4:symbol<="0";
                    6'd5:symbol<="0";
                    6'd9:symbol<="R";
                    6'd10:symbol<="E";
                    6'd11:symbol<="C";
                    6'd12:symbol<="T";
                    6'd14:symbol<="L";
                    6'd22:symbol<="D";
                    6'd23:symbol<="9";
                    6'd24:symbol<="6";
                    6'd28:symbol<="Q";
                    6'd29:symbol<="6";
                    6'd33:symbol<="Z";
                    6'd34:symbol<="N";
                    6'd35:symbol<="C";
                    6'd36:symbol<="C";
                    default:symbol<=" ";
                endcase
                else if(has)case(next)
                    6'd1:symbol<="R";
                    6'd2:symbol<="O";
                    6'd3:symbol<="I";
                    6'd6:symbol<="X";
                    6'd7:symbol<=x_neg ? "-" : "+";
                    6'd8:symbol<={4'h3,x_bcd[15:12]};
                    6'd9:symbol<={4'h3,x_bcd[11:8]};
                    6'd10:symbol<={4'h3,x_bcd[7:4]};
                    6'd11:symbol<={4'h3,x_bcd[3:0]};
                    6'd14:symbol<="Y";
                    6'd15:symbol<=y_neg ? "-" : "+";
                    6'd16:symbol<={4'h3,y_bcd[15:12]};
                    6'd17:symbol<={4'h3,y_bcd[11:8]};
                    6'd18:symbol<={4'h3,y_bcd[7:4]};
                    6'd19:symbol<={4'h3,y_bcd[3:0]};
                    6'd22:symbol<="Z";
                    6'd23:symbol<=z_neg ? "-" : "+";
                    6'd24:symbol<={4'h3,z_bcd[15:12]};
                    6'd25:symbol<={4'h3,z_bcd[11:8]};
                    6'd26:symbol<={4'h3,z_bcd[7:4]};
                    6'd27:symbol<={4'h3,z_bcd[3:0]};
                    6'd30:symbol<="M";
                    6'd31:symbol<="M";
                    6'd35:symbol<="R";
                    6'd36:symbol<="A";
                    6'd37:symbol<="W";
                    default:symbol<=" ";
                endcase
                else case(next)
                    6'd1:symbol<="N";
                    6'd2:symbol<="O";
                    6'd4:symbol<="R";
                    6'd5:symbol<="O";
                    6'd6:symbol<="I";
                    6'd35:symbol<="R";
                    6'd36:symbol<="A";
                    6'd37:symbol<="W";
                    default:symbol<=" ";
                endcase
            end
            if(x[4:0]==27)pattern<=glyph(symbol);
            if(x[4:0]==28)case(y[4:2])
                0:dots<=pattern[34:30];1:dots<=pattern[29:25];2:dots<=pattern[24:20];
                3:dots<=pattern[19:15];4:dots<=pattern[14:10];5:dots<=pattern[9:5];
                6:dots<=pattern[4:0];default:dots<=0;
            endcase
        end
    end
    wire title=(y>=32 && y<60);
    wire caption=(y>=640 && y<668);
    wire text_dot=x>=32 && x[4:2]<5 && dots[4-x[4:2]];
    wire [9:0] v=y-10'd120;
    wire [9:0] dx0=x[9:0]-left[9:0],dx1=right[9:0]-x[9:0];
    wire [9:0] dy0=v-top[9:0],dy1=bottom[9:0]-v;
    wire inside_roi=(x<640 && y>=120 && y<600 && x>=left[10:0] && x<=right[10:0] &&
                    v>=top[9:0] && v<=bottom[9:0]);
    wire mark=has && inside_roi &&
       (((dx0<2 || dx1<2) && (dy0<16 || dy1<16)) ||
        ((dy0<2 || dy1<2) && (dx0<16 || dx1<16)));

    function [23:0] zone;
        input [1:0] severity;
        begin
            case(severity)
                0:zone=24'h32c99e;
                1:zone=24'hffc459;
                2:zone=24'hff574c;
                default:zone=24'h8e9db3;
            endcase
        end
    endfunction
    wire [1:0] which=(active[203:202]==2'b11 || !active[207]) ? 2'b11 :
        x[10:8]==0 ? active[193:192] : x[10:8]==1 ? active[195:194] :
        x[10:8]==2 ? active[197:196] : x[10:8]==3 ? active[199:198] : active[201:200];
    // Thirty discrete nonzero codes; left to right follows increasing disparity.
    wire [4:0] column=x[8:4]-5'd13;
    wire [7:0] value={column,3'd4};
    wire [7:0] ramp={value[5:0],value[5:4]};
    always @(posedge pix)begin
        overlay<=1;
        if(prst)begin overlay<=0;ink<=0;end
        else if((title || caption) && text_dot)begin
            if(caption && x>=1120)ink<=zone(active[207]?active[203:202]:2'b11);
            else if((title && x<192) || (caption && x<160))ink<=24'h42efce;
            else ink<=24'he2effb;
        end
        else if(y>=80 && y<92 && x>=720 && x<1200)begin
            case(value[7:6])
                0:ink<={8'd0,ramp,8'hff};
                1:ink<={8'd0,8'hff,~ramp};
                2:ink<={ramp,8'hff,8'd0};
                default:ink<={8'hff,~ramp,8'd0};
            endcase
        end
        else if(y>=83 && y<89 && x>=32 && x<616)ink<=24'h286860;
        else if(y>=684 && y<700 && x[7:0]>=8 && x[7:0]<248)ink<=zone(which);
        else if(mark)ink<=24'h42efce;
        else if(y<120 || y>=600)ink<=24'h0b1622;
        else begin ink<=0;overlay<=0;end
    end
endmodule
