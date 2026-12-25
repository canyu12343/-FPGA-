// Raw dual-luma monitoring only. No image RAM, data-path gates or host input.
// The ADC/ISP has removed local contrast if two full 11-tap windows in a
// row are saturated. Require two adjacent such rows per eye in one 7-row
// band. Raw rows may be vertically displaced prior to the remapper.
module highlight_v11(
    input wire clk,clear,fire,eol,sample,
    input wire [7:0] left,right,
    output reg flat_area
);
    reg [4:0] lrun,rrun;
    reg lon,ron;
    reg [5:0] lhist,rhist;
    wire ls=sample && left>=8'd248;
    wire rs=sample && right>=8'd248;
    wire [6:0] lw={lhist,lon || (ls && lrun>=5'd21)};
    wire [6:0] rw={rhist,ron || (rs && rrun>=5'd21)};
    wire double_l=|(lw[6:1]&lw[5:0]);
    wire double_r=|(rw[6:1]&rw[5:0]);
    always @(posedge clk) begin
        if(clear) begin
            flat_area<=1'b0;
            lrun<=0; rrun<=0;
            lon<=0; ron<=0;
            lhist<=0; rhist<=0;
        end else if(fire) begin
            if(eol) begin
                if(double_l && double_r) flat_area<=1'b1;
                lhist<=lw[5:0]; rhist<=rw[5:0];
                lrun<=0; rrun<=0;
                lon<=0; ron<=0;
            end else begin
                if(!ls) lrun<=0;
                else if(lrun<5'd22) lrun<=lrun+1'b1;
                if(!rs) rrun<=0;
                else if(rrun<5'd22) rrun<=rrun+1'b1;
                if(ls && lrun>=5'd21) lon<=1'b1;
                if(rs && rrun>=5'd21) ron<=1'b1;
            end
        end
    end
endmodule
