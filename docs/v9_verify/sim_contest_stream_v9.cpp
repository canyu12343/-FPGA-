// Fully asynchronous display, TX, camera and system clock simulation.
// One tick is 1/(297 GHz). Stimulus includes all blanking byte times.
#include "Vtb_contest_stream_v9.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <vector>
#include <string>
using u64=uint64_t;
using byte=uint8_t;
using Chip=Vtb_contest_stream_v9;
constexpr int W=640,H=480,N=W*H;
constexpr u64 REF=11000,TX=2376,PIX=4000,PC=12375,PERIOD=800000;
static u64 now=0;
double sc_time_stamp(){return now/297.;}
static int mode,frames,skew,swap_eyes;
static void check(bool ok,const char* why){
    if(!ok){std::fprintf(stderr,"FAIL %s @ %.6f ms\n",why,now/297000000.);throw std::runtime_error(why);}
}
static std::vector<byte> images(N*2*3);
static unsigned code(int f,int e,int k){
    auto y=images[((f-1)%3*2+e)*N+k];
    return ((y>>3)<<11)|((y>>2)<<5)|(y>>3);
}
static byte expected(int f,int e,int k){
    unsigned z=code(f,e^swap_eyes,k);
    unsigned r=z>>11,g=(z>>5)&63,b=z&31;
    return (8*r+(r>>2)+8*g+2*(g>>4)+8*b+(b>>2))>>2;
}
struct Source{
    int step;
    void drive(CData& vs,CData& h,CData& d,int e){
        int t=step++;vs=0;h=0;d=0;
        if(t<0){h=(t+2*int(PERIOD))%1600<1280;return;}
        int f=t/PERIOD+1,u=t%PERIOD;
        if(f>frames+1)return;
        vs=u<8;
        if(u<32 || f==frames+1)return;
        u-=32;
        int y=u/1600,x=u%1600;
        bool bad=mode==1 && f==2 && e==0 && y==111;
        if(y>=480 || x>=(bad ?1279:1280))return;
        h=1;
        d=(code(f,e,y*640+(x>>1))>>(x%2?0:8))&255;
    }
};
static unsigned palette(unsigned q){
    if(!q || q>=6144)return 0;
    unsigned v=q<1024?std::max(1u,q/8):q<3072?96+q/32:144+q/64;
    v=(v/8)*8+4;
    unsigned f=((v&63)<<2)+((v>>4)&3);
    switch(v>>6){
    case 0:return (f<<8)|255;
    case 1:return 65535-f;
    case 2:return (f<<16)|65280;
    default:return (255<<16)|((255-f)<<8);
    }
}
static void stats(Chip& d){
    std::printf("%.5f ms id=%u dline=%d line=%d boot=%d/%d acks=%d ok=%u lost=%u in=%u done=%u drops=%u reason=%X flags=%02x rj=%x overflow=%d commits=%u rejects=%u over=%u display=%u skip=%u\n",
       now/297000000.,d.id,int(int16_t(d.dline)),d.line_ok,d.booted,d.failed,d.chunks,d.ok,d.lost,d.admissions,d.done,d.drops,d.reason,d.fault,d.rj,d.overflow,d.commits,d.rejects,d.overruns,d.sent,d.skip);
    std::fflush(stdout);
}
struct Monitor{
    int n=0,j=0,id=0,accepted=0,killed=0,max_l=0,max_r=0,max_q=0,panels=0,bytes=0,gap=0,last_display=0;
    FILE* packets=fopen("frames.wire","wb");
    std::vector<byte> out;
    std::array<std::vector<byte>,3> bank;
    std::array<int,3> tags{{0,0,0}};
    void trace(Chip& d){
        if(d.request || d.commit || d.cancel || d.failed)stats(d);
        check(!d.failed,"boot");
        if(d.launch){
            n=0;j=0;id=d.id;out.clear();
            check(d.booted && d.chunks==10 && std::abs(int(int16_t(d.dline)))<=1 &&
                std::abs(int32_t(d.dt))<=int(std::min(d.href_l,d.href_r)),"unverified camera admission");
        }
        if(d.fire){
            check(n<N && d.yx==unsigned(((n/640)<<16)|(n%640)),"input order");
            check(d.il==expected(id,0,n) && d.ir==expected(id,1,n),"camera line identity");
            n++;
        }
        if(d.valid && d.active && !d.cancel){
            check(j<N && d.first==(j==0) && d.last==(j%640==639) && d.ofid==unsigned(id),"depth marker or ID");
            check((d.joined_pair&255)==expected(id,0,j) && (d.joined_pair>>8)==expected(id,1,j),"raw/Q6 alignment");
            out.push_back(d.joined_pair&255);out.push_back(d.joined_pair>>8);
            bool inside=(j%640<639 && j/640<479);
            for(int eye=0;eye<2;eye++){
                int lum=eye?d.rc:d.lc,ex=inside?expected(id,eye,j):0;
                if(lum!=ex){
                    std::printf("frame %d at x=%d y=%d eye=%d got=%d expected=%d\n",id,j%640,j/640,eye,lum,ex);
                    check(false,"identity remap");
                }
                out.push_back(lum);
            }
            out.push_back(d.q&255);out.push_back(d.q>>8);out.push_back(d.conf);
            j++;
        }
        if(d.commit){
            check(j==N && n==N && unsigned(id)==d.ofid,"incomplete source");
            check(!d.rj && d.ack==d.pub && d.viewer!=d.owner,"invalid token");
            std::string filename="core_"+std::to_string(id)+".raw";
            FILE* f=fopen(filename.c_str(),"wb");check(f && fwrite(out.data(),1,out.size(),f)==out.size(),"write raw");fclose(f);
            bank[d.owner]=out;tags[d.owner]=id;
            accepted++;
        }
        if(d.cancel){std::printf("cancel %d prefix=%d/%d\n",id,n,j);killed++;}
        max_l=std::max(max_l,int(d.lq));max_r=std::max(max_r,int(d.rq));max_q=std::max(max_q,int(d.oq));
    }
    void wire(Chip& d){
        if(d.en){
            if(!bytes && ftell_dummy)check(gap>=12,"IFG");
            fputc(d.octet,packets);bytes++;gap=0;ftell_dummy=true;
        }else{
            check(!bytes || bytes==1494,"incorrect length");
            bytes=0;gap++;
        }
    }
    bool ftell_dummy=false;
    void panel(Chip& d){
        int x=d.vx,y=d.vy;
        check(d.de==(x<1280 && y<720) && d.hs==(x>=1390 && x<1430) && d.vs==(y>=725 && y<730),"720p raster");
        if(!d.image || !d.de)return;
        check(d.viewer!=d.owner && d.viewer<3 && tags[d.viewer]>0,"display ownership");
        auto& pic=bank[d.viewer];
        unsigned rgb=0;
        if(y>=120 && y<600){
            int k=((y-120)/2*2*640+(x%640)/2*2)*7+2;
            unsigned y4=(pic[k]*15u+128u)/256u;
            rgb=x<640?y4*17u*65793u:palette(pic[k+2]+256*pic[k+3]);
        }
        if(rgb!=d.rgb){std::printf("at %d,%d read=%d expected=%06x got=%06x\n",x,y,d.viewer,rgb,d.rgb);check(false,"preview mismatch");}
        if(x==1279 && y==719){panels++;last_display=tags[d.viewer];}
    }
};
int main(int argc,char** argv){
    try{
        if(argc!=6)return 2;
        frames=std::atoi(argv[1]);skew=std::atoi(argv[2]);mode=std::atoi(argv[3]);swap_eyes=std::atoi(argv[4]);
        check(frames>=1 && frames<=32 && std::abs(skew)<=3190,"stimulus");
        setvbuf(stdout,nullptr,_IONBF,0);
        FILE* file=fopen(argv[5],"rb");check(file && fread(images.data(),1,images.size(),file)==images.size(),"stimulus file");fclose(file);
        Chip d;Monitor m;
        d.tx=0;d.clk=0;d.pix=0;d.pc1=0;d.pc2=0;d.rstn=0;d.lock_ok=0;d.link_ok=0;d.key=1;
        d.vs1=d.vs2=d.h1=d.h2=d.left=d.right=0;d.eval();
        int phase=62000;
        Source left{-phase},right{-phase-skew};
        u64 t=303,p=373,c=91,a=202,b=705;
        u64 end=(phase+frames*PERIOD+760000)*PC;
        for(;;){
            now=std::min({t,p,c,a,b});if(now>end)break;
            d.rstn=now>297000;
            bool check_now=now>2970000;
            d.lock_ok=d.rstn && !(mode==2 && left.step>=1030000 && left.step<1170000);
            d.link_ok=d.rstn && mode!=3;
            bool tx=now==t,vid=now==p,common=now==c,l=now==a,r=now==b;
            if(l){left.drive(d.vs1,d.h1,d.left,0);a+=PC;}
            if(r){right.drive(d.vs2,d.h2,d.right,1);b+=PC;}
            if(vid)p+=PIX;
            if(tx)t+=TX;
            if(common)c+=REF;
            if(common && check_now)m.trace(d);
            d.tx=tx;d.pix=vid;d.clk=common;d.pc1=l;d.pc2=r;d.eval();
            if(check_now){
                if(tx)m.wire(d);
                if(vid)m.panel(d);
                if(now>50000*PC && !d.booted){stats(d);check(false,"ROM watchdog");}
            }
            d.tx=0;d.pix=0;d.clk=0;d.pc1=0;d.pc2=0;d.eval();
        }
        stats(d);
        std::printf("raw_fifo_peak=%u phase=%d lines=%u/%u\n",d.raw_peak,int32_t(d.dt),d.href_l,d.href_r);
        if(mode==4){
            check(d.id>=unsigned(frames) && d.lost>=unsigned(frames) && !d.admissions && !d.ok &&
                  !d.sent && !d.commits && !m.accepted && ftell(m.packets)==0 &&
                  std::abs(int(int16_t(d.dline)))==1 && std::abs(int32_t(d.dt))>int(std::min(d.href_l,d.href_r)),
                  "sub-line gate is not strict");
            fclose(m.packets);d.final();std::puts("PASS exact gate rejected magnitude between one and two lines");
            return 0;
        }
        int expected_count=frames-((mode==1 || mode==2)?1:0);
        std::printf("mode=%d accepted=%d killed=%d peak_left=%d peak_right=%d peak_net=%d hdmi=%d last_display=%d wire=%ld\n",
            mode,m.accepted,m.killed,m.max_l,m.max_r,m.max_q,m.panels,m.last_display,ftell(m.packets));
        check(!m.bytes && ((mode==3)==(ftell(m.packets)==0)),"network output");
        fclose(m.packets);
        check(m.accepted==expected_count && d.ok==d.commits && d.commits==unsigned(expected_count) &&
              d.lost==unsigned(frames-expected_count) && !d.overruns && !d.overflow && !d.rj,"frame accounting");
        check(!d.skip && d.sent==d.ok && m.panels>=expected_count && m.last_display==frames,"HDMI publication");
        check(d.drops==unsigned(frames-expected_count) && d.admissions==unsigned(frames) && d.done==d.commits,"credit accounting");
        d.final();std::puts("PASS integrated OSC9: RGB565, timestamps, grid, D96 Q6, ZNCC11, gated Ethernet & HDMI");
        return 0;
    }catch(const std::exception& e){return 1;}
}
