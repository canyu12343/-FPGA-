// Reflected frame CRC32 over 7 bytes per accepted tuple, low byte first.
// Each row expands 56 ordinary 0xedb88320 steps in GF(2).
module contest_crc_v9(input [31:0] c,input [55:0] pixel,output [31:0] result);
    wire [87:0] v={pixel,c};
    assign result[0]=^(v & 88'h04d101df481b4edf481b4e);
    assign result[1]=^(v & 88'h09a203be90369cbe90369c);
    assign result[2]=^(v & 88'h1344077d206d397d206d39);
    assign result[3]=^(v & 88'h26880efa40da72fa40da72);
    assign result[4]=^(v & 88'h4d101df481b4e5f481b4e5);
    assign result[5]=^(v & 88'h9a203be90369cbe90369cb);
    assign result[6]=^(v & 88'h3091760d4ec8d80d4ec8d8);
    assign result[7]=^(v & 88'h6122ec1a9d91b11a9d91b1);
    assign result[8]=^(v & 88'hc245d8353b2363353b2363);
    assign result[9]=^(v & 88'h805ab1b53e5d89b53e5d89);
    assign result[10]=^(v & 88'h046462b534a05cb534a05c);
    assign result[11]=^(v & 88'h08c8c56a6940b96a6940b9);
    assign result[12]=^(v & 88'h11918ad4d28172d4d28172);
    assign result[13]=^(v & 88'h232315a9a502e4a9a502e4);
    assign result[14]=^(v & 88'h46462b534a05c8534a05c8);
    assign result[15]=^(v & 88'h8c8c56a6940b90a6940b90);
    assign result[16]=^(v & 88'h1dc9ac92600c6f92600c6f);
    assign result[17]=^(v & 88'h3b935924c018df24c018df);
    assign result[18]=^(v & 88'h7726b2498031bf498031bf);
    assign result[19]=^(v & 88'hee4d649300637e9300637e);
    assign result[20]=^(v & 88'hd84bc8f948ddb3f948ddb3);
    assign result[21]=^(v & 88'hb446902dd9a0292dd9a029);
    assign result[22]=^(v & 88'h6c5c2184fb5b1d84fb5b1d);
    assign result[23]=^(v & 88'hd8b84309f6b63a09f6b63a);
    assign result[24]=^(v & 88'hb5a187cca5773acca5773a);
    assign result[25]=^(v & 88'h6f920e4602f53b4602f53b);
    assign result[26]=^(v & 88'hdf241c8c05ea778c05ea77);
    assign result[27]=^(v & 88'hba9938c743cfa0c743cfa0);
    assign result[28]=^(v & 88'h71e37051cf840e51cf840e);
    assign result[29]=^(v & 88'he3c6e0a39f081da39f081d);
    assign result[30]=^(v & 88'hc35cc098760b7498760b74);
    assign result[31]=^(v & 88'h826880efa40da7efa40da7);
endmodule
