// Event-driven asynchronous clocks at 27, 125, 74.25, 24, 24 MHz.
// A 297 GHz integer timebase exactly divides all five rising-edge rates.
#include "Vtb_native_stream_v9.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <vector>
using u64=uint64_t;
using u32=uint32_t;
static constexpr u64 REF=11000, TX=2376, PIX=4000, PC=12375, PERIOD=800000;
static u64 now=0;
double sc_time_stamp(){return now/297.;}
static int mode, frames, skew, phase;
static void check(bool ok, const char* what) {
    if (!ok) { std::fprintf(stderr,"FAIL %s at %.6f ms mode=%d skew=%d phase=%d\n",what,now/297000000.,mode,skew,phase); throw std::runtime_error(what); }
}
static unsigned rgb565(int id, int eye, int x, int y) {
    return ((eye?x*11+y*557+765:x*71+y*179)+id*18139+(id^x)*131+(y%5)*x)&65535;
}
static unsigned gray(int id, int eye, int x, int y) {
    unsigned z=rgb565(id,eye,x,y);
    unsigned r=z>>11,g=(z>>5)&63,b=z&31;
    return (8*r+(r>>2)+8*g+2*(g>>4)+8*b+(b>>2))>>2;
}
struct Source {
    int step;
    void drive(CData& vs, CData& href, CData& data, int eye){
        // Two pre-lock line intervals establish the measured line period.
        int t=step++;
        vs=0;href=0;data=0;
        if(t<0){href=(t+2*int(PERIOD))%1600<1280;return;}
        int f=t/PERIOD+1,u=t%PERIOD;
        if(f>frames+2)return;
        vs=u<8;
        if(u<32)return;
        u-=32;
        int y=u/1600,x=u%1600;
        bool short_line=mode==1 && f==4 && eye==0 && y==111;
        if(y>=480 || x>=(short_line?1278:1280))return;
        href=1;
        data=(rgb565(f,eye,x>>1,y)>>(x%2?0:8))&255;
    }
};
struct Wire {
    std::array<unsigned,1350> oct;
    int i=0,pairs=0,patterns=0,expect=0,previous=0,last=0;
    u64 prev_time=0;
    static u32 step(u32 c,unsigned byte){
        c^=byte;
        for(int j=0;j<8;j++)c=(c>>1)^((c&1)?0xedb88320u:0u);
        return c;
    }
    void push(bool en,unsigned b) {
        if(!en){check(!i || i==1350,"short Ethernet frame");i=0;return;}
        check(i<1350,"long Ethernet frame");
        oct[i++]=b;
        if(i!=1350)return;
        u32 c=0xffffffffu;
        for(int j=8;j<1346;j++)c=step(c,oct[j]);
        for(int j=0;j<4;j++)check(((~c>>(8*j))&255)==oct[1346+j],"FCS");
        check(oct[7]==0xd5 && oct[50]==79 && oct[51]==83 && oct[52]==86 && oct[53]==56,"OSV8");
        auto word=[this](int j){return (oct[j]<<8)|oct[j+1];};
        int fid=(word(54)<<16)|word(56), row=word(58), flag=word(64);
        check((flag==1 || flag==2) && word(60)==480 && word(62)==640,"packet metadata");
        check(row==expect,"UDP row index");
        if(!row){previous=fid;check(flag==2 || (fid>last && (mode!=1 || fid!=4)),"published stale or damaged image");}
        else check(previous==fid && now-prev_time==6000*TX,"row cadence or mixed sequence");
        prev_time=now;
        for(int x=0;x<640;x++)for(int eye=0;eye<2;eye++){
            unsigned y=flag==2?(((row+x)&255)^(eye?255:0)):gray(fid,eye,x,row);
            if(y!=oct[66+2*x+eye]){
                std::fprintf(stderr,"UDP fid=%d row=%d eye=%d x=%d expected=%u actual=%u\n",fid,row,eye,x,y,oct[66+2*x+eye]);
                check(false,"MAC luma");
            }
        }
        if(++expect==480){
            expect=0;
            if(flag==2)patterns++;
            else {pairs++;last=fid;}
        }
    }
};
struct Panel {
    int count=0,full=0,last=0,pattern_pixels=0,black=0,live_fid=0;
    void push(Vtb_native_stream_v9& dut) {
        int x=dut.x,y=dut.y;
        check(dut.de==(x<1280 && y<720),"DE");
        check(dut.hs==(x>=1390 && x<1430),"HS");
        check(dut.vs==(y>=725 && y<730),"VS");
        if(!dut.de){check(!dut.rgb,"nonzero blanking");return;}
        if(dut.pattern){
            static const unsigned bars[8]={0xffffff,0xffff00,0x00ffff,0x00ff00,0xff00ff,0xff0000,0x0000ff,0};
            check(dut.rgb==bars[x/160],"test pattern");pattern_pixels++;return;
        }
        if(!dut.valid || y<120 || y>=600){
            check(!dut.rgb,"old live content");if(x==1279 && y==599){check(!count,"partial stale image");black++;}return;
        }
        int fid=dut.display_id;
        if(x==0 && y==120){check(!count && fid>=last && fid>=2,"display frame order");live_fid=fid;}
        check(fid==live_fid && (mode!=1 || fid!=4),"tearing or short frame");
        unsigned v=gray(fid,x>=640,x%640,y-120);
        if(dut.rgb!=0x010101*v){
            std::fprintf(stderr,"HDMI %d %d id=%d got=%06x want=%02x\n",x,y,fid,dut.rgb,v);
            check(false,"HDMI luma");
        }
        count++;
        if(x==1279 && y==599){
            check(count==614400,"partial image");full++;count=0;last=fid;
        }
    }
};
int main(int argc,char** argv){
  try {
    if(argc!=5)return 2;
    frames=std::atoi(argv[1]);skew=std::atoi(argv[2]);phase=std::atoi(argv[3]);mode=std::atoi(argv[4]);
    check(frames>=4 && phase>=10000 && std::abs(skew)<=3180,"stimulus");
    Vtb_native_stream_v9 d;
    d.tx=0;d.clk=0;d.pix=0;d.pc1=0;d.pc2=0;d.rstn=0;d.lock_ok=0;d.link_ok=0;d.key=1;
    d.vs1=d.vs2=d.h1=d.h2=d.left=d.right=0;
    d.eval();
    Source left{-phase},right{-phase-skew};
    u64 t=303,p=373,c=91,a=202,b=705;
    u64 end=(phase+(frames+1)*PERIOD+740000+(mode==5?2200000:0))*PC;
    Wire wire;Panel screen;
    int peak=0,max_fetch=0,overlap=0,tx_active=0;
    u64 released_clocks=0;
    for(;;) {
        now=std::min({t,p,c,a,b});if(now>end)break;
        d.rstn=now>297000;
        bool check_now=now>2970000;
        int f=left.step<0?0:left.step/PERIOD+1;
        d.lock_ok=d.rstn && !(mode==2 && f==4);
        d.link_ok=d.rstn && mode!=4;
        d.key=!(mode==3 && f>=3 && f<=4);
        bool tx=now==t,vid=now==p,common=now==c,l=now==a,r=now==b;
        if(l){left.drive(d.vs1,d.h1,d.left,0);a+=PC;}
        if(r){right.drive(d.vs2,d.h2,d.right,1);b+=PC;}
        if(vid)p+=PIX;
        if(tx)t+=TX;
        if(common)c+=REF;
        d.tx=tx;d.pix=vid;d.clk=common;d.pc1=l;d.pc2=r;d.eval();
        if(check_now){
            if(tx){
                wire.push(d.en,d.octet);
                check(!d.err && !d.hazard,"HDMI underflow, uncredited write or MAC address conflict");
                peak=std::max(peak,std::max(int(d.queued1),int(d.queued2)));
                max_fetch=std::max(max_fetch,int(d.wait_cyc));
                if(d.en)tx_active++;
                if(d.scanning && d.busy)overlap++;
                if(d.scanning){
                    if(d.write1 && d.wb1==d.scan_bank){check(d.addr1/640<d.released,"left writer overtook scan");released_clocks++;}
                    if(d.write2 && d.wb2==d.scan_bank){check(d.addr2/640<d.released,"right writer overtook scan");released_clocks++;}
                }
            }
            if(vid) {
                screen.push(d);
                // No VSYNC arrivals for over three camera periods, even if
                // the external lock indication incorrectly stays high.
                if(mode==5 && now>(phase+(frames+1)*PERIOD+2460000)*PC)
                    check(!d.valid && (!d.de || !d.rgb),"stale image timeout");
            }
        }
        d.tx=0;d.pix=0;d.clk=0;d.pc1=0;d.pc2=0;d.eval();
    }
    std::printf("mode=%d frames=%d skew=%d phase=%d dline=%d complete_udp=%d hdmi=%d blank=%d lost=%u last_id=%u fifo_peak=%d max_line_clocks=%d mac_scan_clocks=%d overlapping_writes=%llu pattern=%d bars_pixels=%d\n",
      mode,frames,skew,phase,int(int16_t(d.dline)),wire.pairs,screen.full,screen.black,d.lost,d.id,peak,max_fetch,overlap,(unsigned long long)released_clocks,wire.patterns,screen.pattern_pixels);
    check(!wire.expect && screen.full>=2 && overlap>0 && max_fetch<2700,"no overlapping complete frames");
    if(mode==0 || mode==4){
        check(d.lost==0 && d.id==frames+1 && screen.full>=frames*2-1,"clean acquisition gap");
        check(screen.last==frames+1,"stale preview");
        check(mode==4?tx_active==0:(wire.pairs==frames && wire.last==frames+1),"unexpected link traffic or gap");
    }
    if(mode==1)check(d.lost>=1 && wire.pairs==frames-1 && wire.last==frames+1,"malformed row recovery");
    if(mode==2)check(wire.pairs<frames && wire.last==frames+1 && screen.last==frames+1,"lock recovery");
    if(mode==3)check(wire.patterns && screen.pattern_pixels>921600 && screen.last==frames+1,"pattern controls");
    if(mode==5)check(wire.pairs==frames && screen.last==frames+1 && !d.valid,"stale boundary");
    d.final();
    std::puts("PASS native VGA stereo, pixel-exact HDMI, arbitration, OSV8 bytes and FCS");
    return 0;
  } catch(const std::exception& e){return 1;}
}
