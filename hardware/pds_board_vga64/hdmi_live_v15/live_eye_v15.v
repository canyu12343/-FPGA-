// RGB565. Each eye has a displayed bank, a pending bank and a writer.
// Read addresses are QVGA row-major. Publish only a complete raster.
module live_eye_v15 #(parameter W=640,H=480,SIZE=W*H/4)(
    input pclk,arst,vsync,href,input [7:0] din,
    input pix,reset,blank,input [16:0] read_addr,
    output reg [7:0] sample,output reg live,show_toggle,malformed
);
    reg [2:0] sr;
    always @(posedge pclk or posedge arst)
        if(arst) sr<=7; else sr<={sr[1:0],1'b0};
    reg [7:0] b0[0:SIZE-1];
    reg [7:0] b1[0:SIZE-1];
    reg [7:0] b2[0:SIZE-1];
    reg v1,h1,half,poison,seen;
    reg [7:0] hi;
    reg [9:0] x,y;
    reg [16:0] addr;
    reg [1:0] wr,pub,rd;
    reg req,ack;
    reg [2:0] req_sync,ack_sync;
    reg [1:0] bank_meta,bank_sync;
    reg [3:0] timeout;
    wire [7:0] r={hi[7:3],hi[7:5]},g={hi[2:0],din[7:5],hi[2:1]},b={din[4:0],din[4:2]};
    wire [9:0] lum={2'd0,r}+{1'd0,g,1'd0}+{2'd0,b};
    wire write=!sr[2] && seen && !vsync && !poison && href && half &&
               !x[0] && !y[0] && x<W && y<H;
    always @(posedge pclk) begin
        if(write && wr==0) b0[addr]<=lum[9:2];
        if(write && wr==1) b1[addr]<=lum[9:2];
        if(write && wr==2) b2[addr]<=lum[9:2];
    end
    always @(posedge pclk) begin
        if(sr[2]) begin
            req<=0;ack_sync<=0;wr<=1;pub<=0;
            v1<=0;h1<=0;seen<=0;half<=0;poison<=0;
            x<=0;y<=0;addr<=0;hi<=0;malformed<=0;
        end else begin
            v1<=vsync;h1<=href;ack_sync<={ack_sync[1:0],ack};
            if(vsync && !v1) begin
                if(seen) begin
                    if(poison || (y!=H) || h1 || href || half || addr!=SIZE)
                        malformed<=1;
                    else if(ack_sync[2]==req) begin
                        pub<=wr;wr<=2'd3-wr-pub;req<=~req;
                    end
                end
                seen<=1;poison<=href;half<=0;x<=0;y<=0;addr<=0;
            end else if(seen) begin
                if(vsync) begin
                    if(href) poison<=1;
                end else if(href) begin
                    if(y>=H || x>=W) poison<=1;
                    half<=~half;
                    if(!half) hi<=din;
                    else if(x<W) x<=x+1'b1;
                    if(write) addr<=addr+1'b1;
                end else if(h1) begin
                    if(x!=W || half || y>=H) poison<=1;
                    if(y<H) y<=y+1'b1;
                    x<=0;half<=0;
                end
            end
        end
    end
    reg [7:0] q0,q1,q2;
    always @(posedge pix) begin
        q0<=b0[read_addr];q1<=b1[read_addr];q2<=b2[read_addr];
        sample<=rd==0 ? q0 : rd==1 ? q1 : q2;
    end
    // pub settles ahead of the three-stage token and is held until ack.
    always @(posedge pix) begin
        if(reset) begin
            req_sync<=0;ack<=0;rd<=0;bank_meta<=0;bank_sync<=0;
            timeout<=0;live<=0;show_toggle<=0;
        end else begin
            req_sync<={req_sync[1:0],req};
            bank_meta<=pub;bank_sync<=bank_meta;
            if(blank) begin
                if(ack!=req_sync[2]) begin
                    rd<=bank_sync;ack<=req_sync[2];live<=1;
                    show_toggle<=~show_toggle;timeout<=0;
                end else if(timeout==9) live<=0;
                else timeout<=timeout+1'b1;
            end
        end
    end
endmodule
