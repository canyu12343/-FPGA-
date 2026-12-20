// Independent display ownership. 160x120 per eye, nearest x4 in a 720p60 raster.
// Clock-crossing mailboxes hold each RAM bank immutable until vertical blank.
module preview_v8(input tx,trst,start,done,tap,input [15:0] pair,
 input pix,prst,bars,output reg [23:0] rgb,output reg de,hs,vs,output reg live);
 (* syn_ramstyle="block_ram" *) reg [15:0] m0[0:16383];
 (* syn_ramstyle="block_ram" *) reg [15:0] ext0[0:4095];
 (* syn_ramstyle="block_ram" *) reg [15:0] m1[0:16383];
 (* syn_ramstyle="block_ram" *) reg [15:0] ext1[0:4095];
 reg [16:0] ptr;
 reg pub,ack,write_frame;
 reg [2:0] ack_s,pub_s,bar_s;
 reg [10:0] x;
 reg [9:0] y;
 reg [3:0] age;
 reg [16:0] base;
 reg [9:0] col;
 reg [15:0] a0,a1,e0,e1;
 reg ext;
 always @(posedge tx) begin
   if(trst) begin pub<=0;ptr<=0;ack_s<=0;write_frame<=0; end
   else begin
     ack_s<={ack_s[1:0],ack};
     if(start) begin write_frame<=pub==ack_s[2];ptr<=0;end
     if(write_frame && tap && ptr<19201) ptr<=ptr+1'b1;
     if(done) begin
       if(write_frame && ptr==19200) pub<=~pub;
       write_frame<=0;
     end
   end
 end
 always @(posedge tx) begin
   if(write_frame && tap && ptr<19200) begin
     if(ptr[14]) begin
       if(pub) ext0[ptr[11:0]]<=pair;else ext1[ptr[11:0]]<=pair;
     end else begin
       if(pub) m0[ptr[13:0]]<=pair;else m1[ptr[13:0]]<=pair;
     end
   end
 end
 wire [16:0] ra=base+col[9:2];
 always @(posedge pix) begin
   a0<=m0[ra[13:0]];a1<=m1[ra[13:0]];
   e0<=ext0[ra[11:0]];e1<=ext1[ra[11:0]];ext<=ra[14];
 end
 reg side,valid,view,d,h,v,which,pattern;
 reg [2:0] color;
 wire [15:0] ab=ext ? (which ? e1:e0) : (which ? a1:a0);
 wire [7:0] gray=side?ab[15:8]:ab[7:0];
 always @(posedge pix) begin
   if(prst) begin
     x<=0;y<=0;ack<=0;live<=0;age<=15;base<=0;col<=0;
     pub_s<=0;bar_s<=0;rgb<=0;de<=0;hs<=0;vs<=0;
     d<=0;h<=0;v<=0;valid<=0;pattern<=0;which<=0;side<=0;view<=0;color<=0;
   end else begin
     pub_s<={pub_s[1:0],pub};bar_s<={bar_s[1:0],bars};
     x<=x==1649?0:x+1'b1;
     if(x==1649) begin
       y<=y==749?0:y+1'b1;
       if(y==749) begin
         base<=0;
         if(pub_s[2]!=ack) begin ack<=pub_s[2];live<=1;age<=0;end
         else if(age<12) age<=age+1'b1;else live<=0;
       end else if(y>=120 && y<599 && y[1:0]==3) base<=base+160;
     end
     if(x==639 || x>=1279) col<=0;else col<=col+1'b1;
     side<=x>=640;which<=ack;view<=y>=120 && y<600;
     valid<=live;pattern<=bar_s[2];
     color<=x<160?7:x<320?6:x<480?3:x<640?2:x<800?5:x<960?4:x<1120?1:0;
     d<=x<1280 && y<720; h<=x>=1390 && x<1430;v<=y>=725 && y<730;
     de<=d;hs<=h;vs<=v;
     if(!d) rgb<=0;
     else if(pattern || !valid) rgb<={{8{color[2]}},{8{color[1]}},{8{color[0]}}};
     else rgb<=view?{3{gray}}:24'd0;
   end
 end
endmodule
