// Local-only diagnostic branch for the MES2L676-200HP. All outputs except
// explicitly requested diagnostics retain their production protocol.
// Neither RX nor the control replies have a path to depth or camera state.
// 27 MHz, 921600-8N2. A5 5E 'PG200G' op ~op nonce_le 8B 3C crc16_le.
// No command is accepted from a bad character or a partially received frame.
module hdmi_guard_rx(
    input clk,rst,rx,can_reply,
    output reg request,output reg [7:0] op,output reg [15:0] nonce
);
    function [15:0] crc16;
        input [15:0] seed; input [7:0] b;
        integer i; reg [15:0] x;
        begin
            x=seed^{b,8'd0};
            for(i=0;i<8;i=i+1)
                x=x[15] ? (x<<1)^16'h1021 : x<<1;
            crc16=x;
        end
    endfunction
    (* ASYNC_REG="TRUE" *) reg [2:0] rx_sync;
    reg [4:0] tick;
    reg [3:0] phase;
    reg [7:0] data;
    reg ready,bad;
    always @(posedge clk)begin
        if(rst)begin
            rx_sync<=3'b111;phase<=12;tick<=0;data<=0;ready<=0;bad<=0;
        end else begin
            rx_sync<={rx_sync[1:0],rx};
            ready<=0;bad<=0;
            if(phase==12)begin
                if(rx_sync[2])phase<=0;
            end else if(phase==0)begin
                if(!rx_sync[2])begin phase<=1;tick<=14;end
            end else if(tick!=0)tick<=tick-1'b1;
            else begin
                tick<=28;
                if(phase==1)begin
                    if(rx_sync[2])begin phase<=0;bad<=1;end
                    else phase<=2;
                end else if(phase<=9)begin
                    data<={rx_sync[2],data[7:1]};
                    phase<=phase+1'b1;
                end else if(!rx_sync[2])begin phase<=12;bad<=1;end
                else if(phase==10)phase<=11;
                else begin ready<=1;phase<=0;end
            end
        end
    end
    reg [3:0] n;
    reg [16:0] age;
    reg [15:0] crc;
    reg [7:0] low;
    reg [95:0] body;
    wire [7:0] cmd=body[55:48];
    wire legal=cmd==8'h00 || cmd==8'h40 || (cmd[7:4]==4'h2 && cmd[2:1]!=2'b11);
    always @(posedge clk)begin
        request<=0;
        if(rst)begin
            n<=0;age<=0;crc<=16'hffff;body<=0;low<=0;op<=0;nonce<=0;
        end else if(bad || age>=17'd81000)begin n<=0;age<=0;end
        else if(ready)begin
            if(n==0 || (n==1 && data!=8'h5e))begin
                n<=data==8'ha5 ? 1:0;
                age<=0;crc<=crc16(16'hffff,8'ha5);
            end else if(n<14)begin
                n<=n+1'b1;crc<=crc16(crc,data);
                if(n>1)body<={data,body[95:8]};
            end else if(n==14)begin low<=data;n<=15;end
            else begin
                n<=0;age<=0;
                if(can_reply && {data,low}==crc && legal &&
                   body[47:0]==48'h473030324750 && body[63:56]==~cmd &&
                   body[95:80]==16'h3c8b)begin
                    op<=cmd;nonce<=body[79:64];request<=1;
                end
            end
        end else if(n!=0)age<=age+1'b1;
    end
endmodule

// Passive tap at the end of the MAC. Keep TXC running continuously. The
// enable and octet output registers have equal delay. Mask data when TXEN
// is zero even if the core keeps generating packets with no link.
// Wait for an actual terminal packet. Never switch part way through an
// OSC9 image or resume on a prefix from a cancelled or uncommitted image.
module hdmi_guard_tx(
    input tx,trst,quiet,input en,input [7:0] octet,
    output reg enabled,output reg [7:0] data,output reg muted
);
    (* ASYNC_REG="TRUE" *) reg [2:0] q;
    reg [10:0] pos;
    reg terminal;
    always @(posedge tx)begin
        if(trst)begin
            q<=0;pos<=0;terminal<=0;enabled<=0;data<=0;muted<=0;
        end else begin
            q<={q[1:0],quiet};
            enabled<=en && !muted;
            data<=(en && !muted) ? octet : 8'd0;
            if(!en)begin
                if(pos==1494 && terminal)muted<=q[2];
                pos<=0;terminal<=0;
            end else begin
                if(!(&pos))pos<=pos+1'b1;
                case(pos)
                    50:terminal<=octet==8'h4f;
                    51:terminal<=terminal && octet==8'h53;
                    52:terminal<=terminal && octet==8'h43;
                    53:terminal<=terminal && octet==8'h39;
                    58:terminal<=terminal && octet==8'h06;
                    59:terminal<=terminal && octet==8'h3f;
                    60:terminal<=terminal && octet==8'h06;
                    61:terminal<=terminal && octet==8'h40;
                    78:terminal<=terminal && octet[0];
                    default:terminal<=terminal;
                endcase
            end
        end
    end
endmodule

// Diagnostic RGB masks apply downstream of measurement. Use a stable,
// synchronized request during vertical blanking, never alter active video.
module hdmi_guard_pixels(
    input pix,prst,input [2:0] choose,input [26:0] pixels,
    output reg [26:0] out,output phase,output reg snap,output reg [5:0] flags
);
    (* ASYNC_REG="TRUE" *) reg [2:0] s1,s2;
    reg [2:0] s3,s4,mode,completed_mode;
    assign phase=mode[2];
    reg vs_in;
    wire [23:0] mask=mode[1:0]==1 ? 24'hf0f0f0 : mode[1:0]==2 ? 24'hc0c0c0 : 24'hffffff;
    always @(posedge pix)begin
        if(prst)begin
            s1<=0;s2<=0;s3<=0;s4<=0;mode<=0;vs_in<=0;out<=0;
        end else begin
            s1<=choose;s2<=s1;s3<=s2;s4<=s3;vs_in<=pixels[0];
            if(pixels[0] && !vs_in && s2==s3 && s3==s4 && s4[1:0]!=3)mode<=s4;
            out<={pixels[26:3]&mask,pixels[2:0]};
        end
    end

    // Count HS, VS, DE and non-black video at the actual DDR input.
    // One exposure can drive several scans. Never infer sensor rate from scans.
    reg de,hs,vs,light,de_d,hs_d,vs_d;
    reg [10:0] hgap,lit;
    reg [9:0] rows,active;
    reg [5:0] hwidth;
    reg [3:0] vwidth;
    reg left,right,armed,mistake;
    wire sop=de && !de_d;
    wire sol=hs && !hs_d;
    wire sof=vs && !vs_d;
    wire bad_h=(sol && hgap!=1650) || (hs_d && !hs && hwidth!=40);
    wire bad_d=(de_d && !de && lit!=1280) || (de && (hs || vs));
    always @(posedge pix)begin
        if(prst)begin
            de<=0;hs<=0;vs<=0;light<=0;de_d<=0;hs_d<=0;vs_d<=0;
            hgap<=0;lit<=0;rows<=0;active<=0;hwidth<=0;vwidth<=0;
            left<=0;right<=0;armed<=0;mistake<=0;snap<=0;flags<=0;
            completed_mode<=0;
        end else begin
            {de,hs,vs}<=out[2:0];light<=|out[26:3];
            de_d<=de;hs_d<=hs;vs_d<=vs;
            hgap<=sol ? 11'd1:hgap+1'b1;
            hwidth<=hs ? hwidth+1'b1:6'd0;
            lit<=de ? lit+1'b1:11'd0;
            if(de)completed_mode<=mode;
            if(sof)begin
                if(armed)begin
                    flags<={completed_mode,left,right,
                            (mistake || rows!=750 || active!=720 || vwidth!=5)};
                    snap<=~snap;
                end
                rows<=0;active<=0;vwidth<=0;
                left<=0;right<=0;mistake<=0;armed<=1;
            end else begin
                if(sol)begin
                    rows<=rows+1'b1;
                    if(vs)vwidth<=vwidth+1'b1;
                end
                if(sop)active<=active+1'b1;
                if(bad_h || bad_d)mistake<=1;
                // Ignore headers, footer and the outermost column.
                if(de && light && active>120 && active<=600 && !sop)begin
                    if(lit<640)left<=1;
                    else if(lit<1279)right<=1;
                end
            end
        end
    end
endmodule

// Never gate or multiplex the 74.25 MHz clock. Launch either on the
// forwarded falling edge (phase 0) or rising edge (phase 1). The latter
// tests the relationship in the vendor top without introducing a half
// length clock pulse. Switch only while BOTH input samples are the
// same black vertical sync vector. Data, DE, HS and VS move as one bus.
module hdmi_guard_pads(
    input pix,prst,phase,input [26:0] pixels,
    output pix_clk,output [26:0] pads,output reg selected
);
    reg [26:0] prior;
    (* syn_preserve=1 *) reg [26:0] first,second;
    always @(posedge pix)begin
        if(prst)begin prior<=0;selected<=0;first<=0;second<=0;end
        else begin
            prior<=pixels;
            if(prior==27'd1 && pixels==27'd1)selected<=phase;
            first<=selected ? prior:pixels;
            second<=pixels;
        end
    end
    GTP_ODDR_E1 #(.ODDR_MODE("SAME_EDGE")) clock_pin(.CLK(pix),
        .D0(1'b0),.D1(1'b1),.CE(1'b1),.RS(1'b0),.Q(pix_clk));
    genvar i;
    generate for(i=0;i<27;i=i+1) begin : each_pin
        GTP_ODDR_E1 #(.ODDR_MODE("SAME_EDGE")) video_pin(.CLK(pix),
            .D0(first[i]),.D1(second[i]),.CE(1'b1),.RS(1'b0),.Q(pads[i]));
    end endgenerate
endmodule

// G25 also resets the PHY and the HDMI receiver. The shared power-on
// signal is an INPUT here. Controller retries can never drive that pin.
// A manual retry is local to the 0xB2 chip. No undocumented writes.
module hdmi_guard_i2c #(
    parameter integer WARMUP=13500000, COOLDOWN=5400000
)(
    input clk,rst,g25,restart,
    inout scl,sda,output ready,fault,busy,
    output [5:0] step,output [2:0] code,
    output [7:0] echo_value,raw_status,output [15:0] polls,
    output reg [1:0] attempts
);
    reg [24:0] delay_count;
    reg [22:0] backoff;
    reg request_reset,confirmed,pending;
    reg [15:0] before_poll;
    wire reset= rst || !g25 || delay_count!=0 || request_reset;
    wire ignored_reset;
    wire problem=|code;
    assign ready=confirmed && !problem && !reset;
    assign fault=problem && attempts==3 && !reset;
    assign busy=(!ready && !fault) || pending;
    probe_control setup(clk,reset,scl,sda,ignored_reset,
                        step,code,echo_value,raw_status,polls);
    always @(posedge clk)begin
        if(rst || !g25)begin
            before_poll<=0;pending<=0;
            delay_count<=WARMUP;backoff<=0;request_reset<=0;
            confirmed<=0;attempts<=0;
        end else if(delay_count!=0)delay_count<=delay_count-1'b1;
        else if(request_reset)begin
            request_reset<=0;confirmed<=0;backoff<=0;pending<=0;
        end else if((restart && fault) || (pending && (polls!=before_poll || problem)))begin
            request_reset<=1;confirmed<=0;attempts<=0;backoff<=0;pending<=0;
        end else if(restart && ready && !pending)begin
            // Wait for STOP on the next status transaction. Do not drop
            // SCL/SDA halfway through a poll when commanded over UART.
            pending<=1;before_poll<=polls;
        end else if(problem)begin
            confirmed<=0;
            if(attempts<3)begin
                if(backoff>=COOLDOWN-1)begin
                    request_reset<=1;attempts<=attempts+1'b1;backoff<=0;
                end else backoff<=backoff+1'b1;
            end
        end else if(step==51 && echo_value==8'h5a && polls!=0)confirmed<=1;
    end
endmodule

module hdmi_guard_v15 #(
    parameter integer WARMUP=13500000, COOLDOWN=5400000,
    parameter integer DEBOUNCE=54000000
)(
    input clk,rst,g25,pix,prst,input [26:0] video,input live,
    inout scl,sda,output pix_clk,output [26:0] pads,output hd_ok,hd_err,
    input [31:0] published,skipped,
    input tx,trst,tx_en,input [7:0] octet,output send,output [7:0] forwarded,
    input uart_rx,can_reply,output reg reply,output [175:0] report
);
    wire command;
    wire [7:0] op;
    wire [15:0] nonce;
    reg [3:0] request_mode;
    reg [25:0] cooldown;
    reg [7:0] commands;
    reg restarted;
    reg [15:0] restart_nonce;
    wire muted;
    wire [26:0] pixels;
    wire phase,snap,applied;
    wire [5:0] flags;
    hdmi_guard_rx reader(clk,rst,uart_rx,can_reply,command,op,nonce);
    hdmi_guard_tx network(tx,trst,request_mode[0],tx_en,octet,send,forwarded,muted);
    hdmi_guard_pixels view(pix,prst,request_mode[3:1],video,pixels,phase,snap,flags);
    hdmi_guard_pads pins(pix,prst,phase,pixels,pix_clk,pads,applied);

    wire [5:0] step;
    wire [2:0] code;
    wire [1:0] attempts;
    wire [7:0] echo_value,raw_status;
    wire [15:0] polls;
    wire busy;
    wire retry=command && op==8'h40 && !busy && cooldown==0 &&
               (!restarted || nonce!=restart_nonce);
    hdmi_guard_i2c #(.WARMUP(WARMUP),.COOLDOWN(COOLDOWN)) control(
        clk,rst,g25,retry,scl,sda,hd_ok,hd_err,busy,step,code,
        echo_value,raw_status,polls,attempts);

    // Only one reply is ever outstanding. No unsolicited serial messages.
    // A duplicate restart ticket cannot consume another recovery cycle.
    always @(posedge clk)begin
        if(rst)begin
            request_mode<=0;commands<=0;reply<=0;
            cooldown<=0;restarted<=0;restart_nonce<=0;
        end else begin
            reply<=command;
            if(cooldown!=0)cooldown<=cooldown-1'b1;
            if(retry)begin
                cooldown<=DEBOUNCE;restart_nonce<=nonce;restarted<=1;
                commands<=commands+1'b1;
            end else if(command && op[7:4]==4'h2)begin
                request_mode<=op[3:0];commands<=commands+1'b1;
            end
        end
    end

    // Each stable six-bit observation is held for an entire raster.
    // The toggle arrives one synchronizer beyond the parallel data.
    (* ASYNC_REG="TRUE" *) reg [2:0] st,qt,pt,lt;
    reg [5:0] fb,fc,last;
    reg seen;
    reg [15:0] scans,lit;
    reg [7:0] bad;
    reg [21:0] timeout;
    always @(posedge clk)begin
        if(rst)begin
            st<=0;qt<=0;pt<=0;lt<=0;fb<=0;fc<=0;last<=0;seen<=0;
            scans<=0;lit<=0;bad<=0;timeout<=22'h3fffff;
        end else begin
            st<={st[1:0],snap};qt<={qt[1:0],muted};
            pt<={pt[1:0],applied};lt<={lt[1:0],live};
            fb<=flags;fc<=fb;
            if(st[2]!=seen)begin
                seen<=st[2];last<=fc;scans<=scans+1'b1;timeout<=0;
                if(fc[2:0]==3'b110)lit<=lit+1'b1;
                if(fc[0] && !(&bad))bad<=bad+1'b1;
            end else if(!(&timeout))timeout<=timeout+1'b1;
        end
    end
    wire [7:0] active={last[5],last[2],last[1],busy,pt[2],last[4:3],qt[2]};
    wire [7:0] state_bits={code,hd_ok,hd_err,lt[2],!(&timeout),g25};
    assign report={scans,lit,bad,published[15:0],skipped[7:0],polls,
                   echo_value,raw_status,step,attempts,state_bits,commands,
                   active,4'h1,request_mode,nonce,op,16'h5fa5};
endmodule
