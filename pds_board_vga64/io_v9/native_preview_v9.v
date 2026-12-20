// Full 640x480 per eye. Read one row ahead, preserve OSV8 wire timing.
// TX clocks/HDMI line = 125e6*1650/74.25e6 = 2777.78. Worst case 1350
// cycles of MAC priority per 6000, then 640 reads plus CDC and three BRAM
// stages. The pixel bus has no combinational path back to the transmitter.
module native_preview_v9 #(
    parameter LEASE=8333333, RETIRE=25000
)(
    input tx,trst,accept,stream_ok,input [31:0] fid,
    input mac_live,mac_bank,mac_owns,input [18:0] mac_rd,
    output bank,output [18:0] rd,input [7:0] l,r,
    input [1:0] started,reply,output [1:0] token,owner,
    input pix,prst,bars,output reg [23:0] rgb,output reg de,hs,vs,
    output reg live,underflow,output reg [31:0] view_id
);
    reg [2:0] ok_pipe;
    reg have,latest,retiring;
    reg [31:0] last_id;
    reg [23:0] ttl;
    reg [15:0] retire;
    wire [1:0] changing,want;
    wire replacing=(changing[0] && want[0]==latest) || (changing[1] && want[1]==latest);
    // Keep the last good pair until its replacement is committed or its
    // lease ends. Usually both VSYNCs arrive less than two lines apart.
    // During this small gap the input FIFO owns the new first rows.
    always @(posedge tx) begin
       if(trst) begin
           ok_pipe<=0;have<=0;latest<=0;last_id<=0;ttl<=0;retire<=0;retiring<=0;
       end else begin
           ok_pipe<={ok_pipe[1:0],stream_ok};
           if(accept) begin
               latest<=mac_bank;last_id<=fid;ttl<=LEASE;retiring<=0;have<=ok_pipe[2];
           end else if(have) begin
               if(!ok_pipe[2] || ttl==0 || (retiring && retire==0)) have<=0;
               else begin
                   ttl<=ttl-1'b1;
                   if(replacing && !retiring) begin retiring<=1;retire<=RETIRE;end
                   else if(retiring) retire<=retire-1'b1;
               end
           end
       end
    end

    reg scanning,scan_bank;
    reg [8:0] fetched;
    genvar k;
    generate for(k=0;k<2;k=k+1) begin: readers
       scan_credit_v9 guard(.tx(tx),.trst(trst),.started(started[k]),.reply(reply[k]),
          .reserve(have),.bank(latest),.mac_live(mac_live),.mac_bank(mac_bank),
          .scanning(scanning),.scan_bank(scan_bank),.fetched(fetched),
          .change(changing[k]),.request_bank(want[k]),.token(token[k]),.owner(owner[k]));
    end endgenerate

    // Bundled-data handshakes: request row stays unchanged until response.
    // The response and frame id remain stable until the next request.
    reg request,response,success;
    reg [8:0] requested,row_m,row_s,returned;
    reg [2:0] req_pipe;
    reg [31:0] frame_id;
    reg [13:0] idle;
    reg fetch;
    reg [18:0] ptr;
    reg [9:0] offset;
    wire read_ok=fetch && offset<640 && !mac_owns;
    assign rd=mac_owns ? mac_rd:ptr;
    assign bank=mac_owns ? mac_bank:scan_bank;
    wire [18:0] row_addr={1'b0,row_s,9'b0}+{3'b0,row_s,7'b0};
    reg [2:0] copied;
    reg [10:0] a0,a1,a2;
    (* syn_ramstyle="block_ram" *) reg [15:0] lines [0:2047];
    always @(posedge tx) begin
       if(copied[2]) lines[a2]<={r,l};
    end
    always @(posedge tx) begin
       if(trst) begin
           req_pipe<=0;row_m<=0;row_s<=0;returned<=0;response<=0;success<=0;
           scanning<=0;scan_bank<=0;fetched<=0;frame_id<=0;ptr<=0;offset<=0;
           fetch<=0;copied<=0;a0<=0;a1<=0;a2<=0;idle<=0;
       end else begin
           req_pipe<={req_pipe[1:0],request};row_m<=requested;row_s<=row_m;
           copied<={copied[1:0],read_ok};
           a0<={returned[0],offset};a1<=a0;a2<=a1;
           if(!fetch && req_pipe[2]!=response) begin
               returned<=row_s;
               offset<=0;ptr<=row_addr;idle<=0;
               if(row_s==0) begin
                   scan_bank<=latest;frame_id<=last_id;fetched<=0;
                   scanning<=have;fetch<=have;
                   if(!have) begin response<=req_pipe[2];success<=0;end
               end else if(scanning && row_s==fetched && row_s<480) fetch<=1;
               else begin
                   scanning<=0;response<=req_pipe[2];success<=0;
               end
           end else if(fetch) begin
               idle<=idle+1'b1;
               if(read_ok) begin offset<=offset+1'b1;ptr<=ptr+1'b1;end
               if(copied[2] && a2[9:0]==639) begin
                   fetch<=0;response<=req_pipe[2];success<=1;idle<=0;
                   fetched<=returned+1'b1;
                   if(returned==479) scanning<=0;
               end else if(idle==8191 && !read_ok && copied==0) begin
                   fetch<=0;response<=req_pipe[2];success<=0;scanning<=0;
               end
           end else if(scanning) begin
               if(idle==8191) scanning<=0;else idle<=idle+1'b1;
           end
       end
    end

    reg [2:0] res_pipe,key_pipe;
    reg [1:0] good_pipe;
    reg [8:0] echo_m,echo_s;
    reg [31:0] id_m,id_s;
    reg [10:0] x;
    reg [9:0] y,col;
    reg display_bars,issued;
    reg [15:0] sample;
    always @(posedge pix) sample<=lines[{y[0],col}];
    reg d,h,v,side,view,valid,pattern;
    reg [2:0] color;
    wire [7:0] gray=side ? sample[15:8]:sample[7:0];
    wire preline=y>=119 && y<599;
    wire ready=res_pipe[2]==request;
    always @(posedge pix) begin
       if(prst) begin
           request<=0;requested<=0;issued<=0;res_pipe<=0;key_pipe<=0;
           good_pipe<=0;echo_m<=0;echo_s<=0;id_m<=0;id_s<=0;
           x<=0;y<=0;col<=0;display_bars<=0;live<=0;view_id<=0;underflow<=0;
           d<=0;h<=0;v<=0;side<=0;view<=0;valid<=0;pattern<=0;color<=0;
           de<=0;hs<=0;vs<=0;rgb<=0;
       end else begin
           res_pipe<={res_pipe[1:0],response};key_pipe<={key_pipe[1:0],bars};
           good_pipe<={good_pipe[0],success};echo_m<=returned;echo_s<=echo_m;
           id_m<=frame_id;id_s<=id_m;
           if(x==0 && preline) begin
               issued<=ready;
               if(ready) begin request<=~request;requested<=y-119;end
           end
           if(x==1649) begin
               x<=0;y<=y==749?0:y+1'b1;
               if(y==749) display_bars<=key_pipe[2];
               if(preline) begin
                   if(!issued || !ready || echo_s!=requested) begin
                       live<=0;underflow<=1;view_id<=0;
                   end else if(y==119) begin
                       live<=good_pipe[1] && !display_bars;
                       view_id<=good_pipe[1] && !display_bars ? id_s:0;
                   end else if(live && (!good_pipe[1] || id_s!=view_id)) begin
                       live<=0;underflow<=1;view_id<=0;
                   end
               end
           end else x<=x+1'b1;
           if(x==639 || x>=1279) col<=0;else col<=col+1'b1;
           side<=x>=640;view<=y>=120 && y<600;
           pattern<=display_bars;valid<=live;
           color<=x<160?7:x<320?6:x<480?3:x<640?2:x<800?5:x<960?4:x<1120?1:0;
           d<=x<1280 && y<720;h<=x>=1390 && x<1430;v<=y>=725 && y<730;
           de<=d;hs<=h;vs<=v;
           if(!d) rgb<=0;
           else if(pattern) rgb<={{8{color[2]}},{8{color[1]}},{8{color[0]}}};
           else if(valid && view) rgb<={3{gray}};
           else rgb<=0;
       end
    end
endmodule
