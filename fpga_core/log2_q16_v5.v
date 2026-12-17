// =============================================================================
// log2_q16_v5.v -- OmniStereo-PG200 v5 Exact Integer Q16 log2(x) Engine (P1.5)
//   - Bit-exact 0-code match to docs/v5_audit/fixed.py::lg for all u31 x > 0
//   - 3-stage pipeline: S0 CLZ+norm -> S1 256x25b ROM -> S2 linear interp
// =============================================================================
module log2_q16_v5 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        in_valid,
    input  wire [30:0] in_x,
    output reg         out_valid,
    output reg         out_pos,
    output reg  [20:0] out_lg_q16
);
    // Stage 0: Priority encoder e = floor(log2(x)) and MSB-aligned shift
    reg [4:0]  e_comb;
    integer    bi;
    always @(*) begin
        e_comb = 5'd0;
        for (bi = 0; bi < 31; bi = bi + 1)
            if (in_x[bi]) e_comb = bi[4:0];
    end
    wire [4:0]  sh_amt = 5'd30 - e_comb;
    wire [30:0] norm_w = in_x << sh_amt;

    reg        s1_v, s1_pos;
    reg [4:0]  s1_e;
    reg [7:0]  s1_j, s1_lo;
    always @(posedge clk) begin
        if (!rst_n) begin
            s1_v <= 1'b0; s1_pos <= 1'b0; s1_e <= 5'd0; s1_j <= 8'd0; s1_lo <= 8'd0;
        end else begin
            s1_v   <= in_valid;
            s1_pos <= (in_x != 31'd0);
            s1_e   <= e_comb;
            s1_j   <= norm_w[29:22];
            s1_lo  <= norm_w[21:14];
        end
    end

    // Stage 1: 256-entry packed {delta[8:0], rom_j[15:0]} LUT ROM
    reg [24:0] rom_val;
    always @(*) begin
        case (s1_j)
            8'd0: rom_val = 25'h1710000;
            8'd1: rom_val = 25'h16F0171;
            8'd2: rom_val = 25'h16E02E0;
            8'd3: rom_val = 25'h16C044E;
            8'd4: rom_val = 25'h16B05BA;
            8'd5: rom_val = 25'h1690725;
            8'd6: rom_val = 25'h169088E;
            8'd7: rom_val = 25'h16609F7;
            8'd8: rom_val = 25'h1660B5D;
            8'd9: rom_val = 25'h1640CC3;
            8'd10: rom_val = 25'h1630E27;
            8'd11: rom_val = 25'h1610F8A;
            8'd12: rom_val = 25'h16010EB;
            8'd13: rom_val = 25'h15F124B;
            8'd14: rom_val = 25'h15E13AA;
            8'd15: rom_val = 25'h15C1508;
            8'd16: rom_val = 25'h15B1664;
            8'd17: rom_val = 25'h15A17BF;
            8'd18: rom_val = 25'h1581919;
            8'd19: rom_val = 25'h1571A71;
            8'd20: rom_val = 25'h1561BC8;
            8'd21: rom_val = 25'h1551D1E;
            8'd22: rom_val = 25'h1531E73;
            8'd23: rom_val = 25'h1531FC6;
            8'd24: rom_val = 25'h1512119;
            8'd25: rom_val = 25'h150226A;
            8'd26: rom_val = 25'h14E23BA;
            8'd27: rom_val = 25'h14E2508;
            8'd28: rom_val = 25'h14C2656;
            8'd29: rom_val = 25'h14B27A2;
            8'd30: rom_val = 25'h14A28ED;
            8'd31: rom_val = 25'h1492A37;
            8'd32: rom_val = 25'h1482B80;
            8'd33: rom_val = 25'h1472CC8;
            8'd34: rom_val = 25'h1452E0F;
            8'd35: rom_val = 25'h1442F54;
            8'd36: rom_val = 25'h1443098;
            8'd37: rom_val = 25'h14231DC;
            8'd38: rom_val = 25'h141331E;
            8'd39: rom_val = 25'h140345F;
            8'd40: rom_val = 25'h13F359F;
            8'd41: rom_val = 25'h13D36DE;
            8'd42: rom_val = 25'h13D381B;
            8'd43: rom_val = 25'h13C3958;
            8'd44: rom_val = 25'h13A3A94;
            8'd45: rom_val = 25'h13A3BCE;
            8'd46: rom_val = 25'h1393D08;
            8'd47: rom_val = 25'h1373E41;
            8'd48: rom_val = 25'h1373F78;
            8'd49: rom_val = 25'h13540AF;
            8'd50: rom_val = 25'h13541E4;
            8'd51: rom_val = 25'h1334319;
            8'd52: rom_val = 25'h133444C;
            8'd53: rom_val = 25'h131457F;
            8'd54: rom_val = 25'h13146B0;
            8'd55: rom_val = 25'h12F47E1;
            8'd56: rom_val = 25'h12F4910;
            8'd57: rom_val = 25'h12D4A3F;
            8'd58: rom_val = 25'h12D4B6C;
            8'd59: rom_val = 25'h12C4C99;
            8'd60: rom_val = 25'h12A4DC5;
            8'd61: rom_val = 25'h12A4EEF;
            8'd62: rom_val = 25'h1295019;
            8'd63: rom_val = 25'h1285142;
            8'd64: rom_val = 25'h127526A;
            8'd65: rom_val = 25'h1265391;
            8'd66: rom_val = 25'h12554B7;
            8'd67: rom_val = 25'h12455DC;
            8'd68: rom_val = 25'h1245700;
            8'd69: rom_val = 25'h1225824;
            8'd70: rom_val = 25'h1225946;
            8'd71: rom_val = 25'h1215A68;
            8'd72: rom_val = 25'h11F5B89;
            8'd73: rom_val = 25'h11F5CA8;
            8'd74: rom_val = 25'h11E5DC7;
            8'd75: rom_val = 25'h11E5EE5;
            8'd76: rom_val = 25'h11C6003;
            8'd77: rom_val = 25'h11B611F;
            8'd78: rom_val = 25'h11B623A;
            8'd79: rom_val = 25'h11A6355;
            8'd80: rom_val = 25'h119646F;
            8'd81: rom_val = 25'h1186588;
            8'd82: rom_val = 25'h11766A0;
            8'd83: rom_val = 25'h11767B7;
            8'd84: rom_val = 25'h11668CE;
            8'd85: rom_val = 25'h11469E4;
            8'd86: rom_val = 25'h1146AF8;
            8'd87: rom_val = 25'h1146C0C;
            8'd88: rom_val = 25'h1126D20;
            8'd89: rom_val = 25'h1126E32;
            8'd90: rom_val = 25'h1116F44;
            8'd91: rom_val = 25'h1107055;
            8'd92: rom_val = 25'h10F7165;
            8'd93: rom_val = 25'h10F7274;
            8'd94: rom_val = 25'h10D7383;
            8'd95: rom_val = 25'h10D7490;
            8'd96: rom_val = 25'h10D759D;
            8'd97: rom_val = 25'h10B76AA;
            8'd98: rom_val = 25'h10B77B5;
            8'd99: rom_val = 25'h10A78C0;
            8'd100: rom_val = 25'h10979CA;
            8'd101: rom_val = 25'h1087AD3;
            8'd102: rom_val = 25'h1087BDB;
            8'd103: rom_val = 25'h1077CE3;
            8'd104: rom_val = 25'h1067DEA;
            8'd105: rom_val = 25'h1067EF0;
            8'd106: rom_val = 25'h1057FF6;
            8'd107: rom_val = 25'h10480FB;
            8'd108: rom_val = 25'h10381FF;
            8'd109: rom_val = 25'h1038302;
            8'd110: rom_val = 25'h1028405;
            8'd111: rom_val = 25'h1018507;
            8'd112: rom_val = 25'h1018608;
            8'd113: rom_val = 25'h1008709;
            8'd114: rom_val = 25'h0FF8809;
            8'd115: rom_val = 25'h0FE8908;
            8'd116: rom_val = 25'h0FE8A06;
            8'd117: rom_val = 25'h0FD8B04;
            8'd118: rom_val = 25'h0FD8C01;
            8'd119: rom_val = 25'h0FC8CFE;
            8'd120: rom_val = 25'h0FB8DFA;
            8'd121: rom_val = 25'h0FA8EF5;
            8'd122: rom_val = 25'h0FA8FEF;
            8'd123: rom_val = 25'h0F990E9;
            8'd124: rom_val = 25'h0F991E2;
            8'd125: rom_val = 25'h0F792DB;
            8'd126: rom_val = 25'h0F893D2;
            8'd127: rom_val = 25'h0F694CA;
            8'd128: rom_val = 25'h0F695C0;
            8'd129: rom_val = 25'h0F596B6;
            8'd130: rom_val = 25'h0F597AB;
            8'd131: rom_val = 25'h0F498A0;
            8'd132: rom_val = 25'h0F39994;
            8'd133: rom_val = 25'h0F39A87;
            8'd134: rom_val = 25'h0F29B7A;
            8'd135: rom_val = 25'h0F29C6C;
            8'd136: rom_val = 25'h0F19D5E;
            8'd137: rom_val = 25'h0F09E4F;
            8'd138: rom_val = 25'h0EF9F3F;
            8'd139: rom_val = 25'h0F0A02E;
            8'd140: rom_val = 25'h0EEA11E;
            8'd141: rom_val = 25'h0EEA20C;
            8'd142: rom_val = 25'h0EDA2FA;
            8'd143: rom_val = 25'h0EDA3E7;
            8'd144: rom_val = 25'h0ECA4D4;
            8'd145: rom_val = 25'h0EBA5C0;
            8'd146: rom_val = 25'h0EBA6AB;
            8'd147: rom_val = 25'h0EBA796;
            8'd148: rom_val = 25'h0E9A881;
            8'd149: rom_val = 25'h0E9A96A;
            8'd150: rom_val = 25'h0E9AA53;
            8'd151: rom_val = 25'h0E8AB3C;
            8'd152: rom_val = 25'h0E8AC24;
            8'd153: rom_val = 25'h0E6AD0C;
            8'd154: rom_val = 25'h0E7ADF2;
            8'd155: rom_val = 25'h0E5AED9;
            8'd156: rom_val = 25'h0E6AFBE;
            8'd157: rom_val = 25'h0E4B0A4;
            8'd158: rom_val = 25'h0E4B188;
            8'd159: rom_val = 25'h0E4B26C;
            8'd160: rom_val = 25'h0E3B350;
            8'd161: rom_val = 25'h0E2B433;
            8'd162: rom_val = 25'h0E2B515;
            8'd163: rom_val = 25'h0E2B5F7;
            8'd164: rom_val = 25'h0E1B6D9;
            8'd165: rom_val = 25'h0E0B7BA;
            8'd166: rom_val = 25'h0E0B89A;
            8'd167: rom_val = 25'h0DFB97A;
            8'd168: rom_val = 25'h0DFBA59;
            8'd169: rom_val = 25'h0DEBB38;
            8'd170: rom_val = 25'h0DEBC16;
            8'd171: rom_val = 25'h0DDBCF4;
            8'd172: rom_val = 25'h0DCBDD1;
            8'd173: rom_val = 25'h0DDBEAD;
            8'd174: rom_val = 25'h0DBBF8A;
            8'd175: rom_val = 25'h0DBC065;
            8'd176: rom_val = 25'h0DBC140;
            8'd177: rom_val = 25'h0DAC21B;
            8'd178: rom_val = 25'h0DAC2F5;
            8'd179: rom_val = 25'h0D9C3CF;
            8'd180: rom_val = 25'h0D8C4A8;
            8'd181: rom_val = 25'h0D8C580;
            8'd182: rom_val = 25'h0D8C658;
            8'd183: rom_val = 25'h0D7C730;
            8'd184: rom_val = 25'h0D7C807;
            8'd185: rom_val = 25'h0D6C8DE;
            8'd186: rom_val = 25'h0D6C9B4;
            8'd187: rom_val = 25'h0D5CA8A;
            8'd188: rom_val = 25'h0D5CB5F;
            8'd189: rom_val = 25'h0D4CC34;
            8'd190: rom_val = 25'h0D4CD08;
            8'd191: rom_val = 25'h0D3CDDC;
            8'd192: rom_val = 25'h0D3CEAF;
            8'd193: rom_val = 25'h0D2CF82;
            8'd194: rom_val = 25'h0D2D054;
            8'd195: rom_val = 25'h0D1D126;
            8'd196: rom_val = 25'h0D1D1F7;
            8'd197: rom_val = 25'h0D1D2C8;
            8'd198: rom_val = 25'h0D0D399;
            8'd199: rom_val = 25'h0CFD469;
            8'd200: rom_val = 25'h0CFD538;
            8'd201: rom_val = 25'h0CFD607;
            8'd202: rom_val = 25'h0CED6D6;
            8'd203: rom_val = 25'h0CED7A4;
            8'd204: rom_val = 25'h0CDD872;
            8'd205: rom_val = 25'h0CDD93F;
            8'd206: rom_val = 25'h0CDDA0C;
            8'd207: rom_val = 25'h0CCDAD9;
            8'd208: rom_val = 25'h0CBDBA5;
            8'd209: rom_val = 25'h0CBDC70;
            8'd210: rom_val = 25'h0CBDD3B;
            8'd211: rom_val = 25'h0CADE06;
            8'd212: rom_val = 25'h0CADED0;
            8'd213: rom_val = 25'h0C9DF9A;
            8'd214: rom_val = 25'h0C9E063;
            8'd215: rom_val = 25'h0C9E12C;
            8'd216: rom_val = 25'h0C8E1F5;
            8'd217: rom_val = 25'h0C8E2BD;
            8'd218: rom_val = 25'h0C7E385;
            8'd219: rom_val = 25'h0C7E44C;
            8'd220: rom_val = 25'h0C6E513;
            8'd221: rom_val = 25'h0C6E5D9;
            8'd222: rom_val = 25'h0C6E69F;
            8'd223: rom_val = 25'h0C5E765;
            8'd224: rom_val = 25'h0C5E82A;
            8'd225: rom_val = 25'h0C4E8EF;
            8'd226: rom_val = 25'h0C4E9B3;
            8'd227: rom_val = 25'h0C4EA77;
            8'd228: rom_val = 25'h0C3EB3B;
            8'd229: rom_val = 25'h0C3EBFE;
            8'd230: rom_val = 25'h0C2ECC1;
            8'd231: rom_val = 25'h0C2ED83;
            8'd232: rom_val = 25'h0C1EE45;
            8'd233: rom_val = 25'h0C2EF06;
            8'd234: rom_val = 25'h0C0EFC8;
            8'd235: rom_val = 25'h0C1F088;
            8'd236: rom_val = 25'h0C0F149;
            8'd237: rom_val = 25'h0BFF209;
            8'd238: rom_val = 25'h0BFF2C8;
            8'd239: rom_val = 25'h0BFF387;
            8'd240: rom_val = 25'h0BFF446;
            8'd241: rom_val = 25'h0BEF505;
            8'd242: rom_val = 25'h0BDF5C3;
            8'd243: rom_val = 25'h0BEF680;
            8'd244: rom_val = 25'h0BDF73E;
            8'd245: rom_val = 25'h0BCF7FB;
            8'd246: rom_val = 25'h0BCF8B7;
            8'd247: rom_val = 25'h0BCF973;
            8'd248: rom_val = 25'h0BBFA2F;
            8'd249: rom_val = 25'h0BBFAEA;
            8'd250: rom_val = 25'h0BBFBA5;
            8'd251: rom_val = 25'h0BAFC60;
            8'd252: rom_val = 25'h0BAFD1A;
            8'd253: rom_val = 25'h0BAFDD4;
            8'd254: rom_val = 25'h0B9FE8E;
            8'd255: rom_val = 25'h0B9FF47;
            default: rom_val = 25'd0;
        endcase
    end

    reg        s2_v, s2_pos;
    reg [4:0]  s2_e;
    reg [7:0]  s2_lo;
    reg [15:0] s2_rom_j;
    reg [8:0]  s2_delta;
    always @(posedge clk) begin
        if (!rst_n) begin
            s2_v <= 1'b0; s2_pos <= 1'b0; s2_e <= 5'd0; s2_lo <= 8'd0;
            s2_rom_j <= 16'd0; s2_delta <= 9'd0;
        end else begin
            s2_v     <= s1_v;
            s2_pos   <= s1_pos;
            s2_e     <= s1_e;
            s2_lo    <= s1_lo;
            s2_rom_j <= rom_val[15:0];
            s2_delta <= rom_val[24:16];
        end
    end

    // Stage 2: Exact linear interpolation (delta * lo + 128) >> 8
    wire [16:0] prod   = s2_delta * s2_lo + 17'd128;
    wire [20:0] lg_sum = {s2_e, s2_rom_j} + {12'd0, prod[16:8]};
    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid <= 1'b0; out_pos <= 1'b0; out_lg_q16 <= 21'd0;
        end else begin
            out_valid  <= s2_v;
            out_pos    <= s2_pos;
            out_lg_q16 <= s2_pos ? lg_sum : 21'd0;
        end
    end
endmodule
