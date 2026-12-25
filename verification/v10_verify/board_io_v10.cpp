// Protocol test only. No serial, Ethernet or physical hardware access.
#include "Vtb_board_io_v10.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <array>
#include <string>
#include <algorithm>
#include <iostream>
#include <memory>
using U=uint64_t;
static U ticks=0;
double sc_time_stamp(){return static_cast<double>(ticks);}
static constexpr unsigned W=640,H=480,N=W*H;
static void need(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
static uint32_t step(uint32_t c,unsigned d){
    for(int n=0;n<8;n++,d>>=1)c=(c>>1)^(((c^d)&1)?0xedb88320u:0u);
    return c;
}
static U pixel(unsigned id,unsigned i){
    uint32_t seed=uint32_t(id*1234567u+i*1789u+(i/W)*1103515245u);
    unsigned q=(i%23==0)?65535:((seed>>6)%6340);
    return U(seed)<<24|q<<8|((seed^(seed>>16))&255);
}
static unsigned color(unsigned id,unsigned x,unsigned y){
    if(y<120||y>=600)return 0;
    U w=pixel(id,((y-120)&~1u)*W+((x%640)&~1u));
    if(x<640)return ((15*(w&255)+128)>>8)*0x111111;
    unsigned q=(w>>8)&65535;
    if(!q||q>=6144)return 0;
    unsigned k=q<1024?std::max(q/8,1u):q<3072?96+q/32:144+q/64;
    unsigned v=(k/8+1)*8-4;
    unsigned f=(v%64)*4+((v%64)>>4);
    switch(v>>6){
      case 0:return (f<<8)+255;
      case 1:return 0xff00+(255-f);
      case 2:return (f<<16)+0xff00;
      default:return 0xff0000+((255-f)<<8);
    }
}
int main(int argc,char**argv){
    Verilated::commandArgs(argc,argv);
    auto d=std::make_unique<Vtb_board_io_v10>();
    auto& t=*d;
    unsigned sys=0,scan=0,seed=17,frames=0,live=0,aged=0,aborts=0;
    U words=0,video=0,active=0,byte=0,good=0,broken=0,verified=0;
    std::array<unsigned,3> tag{};
    unsigned len=0,crc=0xffffffff;
    bool last=false,skip_wire=false;
    auto pulse=[&](bool net,bool screen,bool allow_check){
        seed=seed*1664525u+1013904223u;
        t.clk=t.tx=t.pix=0;t.eval();
        const unsigned wb=t.writer;
        const auto pub=t.published;
        t.clk=(sys+=108)>=500;if(t.clk)sys-=500;
        t.tx=net;
        t.pix=screen&&((scan+=297)>=500);if(t.pix)scan-=500;
        t.eval();
        ++ticks;
        if(t.rst){
            last=false;tag.fill(0);len=0;skip_wire=false;
            return;
        }
        if(t.different||t.over_address){
            std::printf("cycle=%llu frame=%d diff=%d address=%d\n",(unsigned long long)ticks,t.fid,t.different,t.over_address);
            throw std::runtime_error("unequal outputs or invalid grant");
        }
        if(t.published!=pub)tag[wb]=t.fid;
        if(t.clk&&t.valid)words++;
        if(t.pix){
            video++;
            if(t.live)live=1;
            if(live&&!t.live)aged=1;
            if(t.de){
                active++;
                // Pin outputs correspond to x-2 on the scanned line.
                // Compare directly in the stable interior of live frames.
                if(t.live&&!t.bars&&allow_check&&t.vx>=2&&t.vx<=1281&&t.vy<720){
                    need(tag[t.reader]!=0,"unpublished bank");
                    need(t.rgb==color(tag[t.reader],t.vx-2,t.vy),"raster oracle");
                    verified++;
                }
            }else need(t.rgb==0,"nonzero blanking");
        }
        if(t.tx){
            if(!t.link)skip_wire=true;
            if(t.enabled){
                if(!last){crc=0xffffffff;len=0;skip_wire=!t.link;}
                if(len<7)need(t.data==0x55,"preamble");
                else if(len==7)need(t.data==0xd5,"start frame");
                else crc=step(crc,t.data);
                byte++;len++;
            }else if(last){
                if(len==1494){need(crc==0xdebb20e3u,"FCS");good++;}
                else {need(skip_wire,"unexpected short datagram");broken++;}
            }
            last=t.enabled;
        }
    };
    auto idle=[&](unsigned n){
        t.launch=t.valid=t.sof=t.eol=t.commit=t.cancel=0;
        for(unsigned i=0;i<n;i++)pulse(true,true,true);
    };
    t.link=1;t.bars=0;t.rst=1;t.fid=0;t.sample=0;idle(200);t.rst=0;
    unsigned held=0;
    for(unsigned test=1;test<=11;test++){
        unsigned i=0,stall=0;
        t.fid=test;
        const bool short_frame=test==2,bad=test==3,full=test==4,starve=test==5||test==6;
        const bool drop=test==7;
        bool first=true;
        unsigned limit=short_frame?47013:N;
        for(;;){
            const bool sysedge=sys+108>=500;
            if(sysedge){
                t.launch=first;t.valid=t.commit=t.cancel=t.sof=t.eol=0;
                if(first)first=false;
                else if(i<limit){
                    if(!stall){
                        t.valid=1;t.sof=i==0;t.eol=i%W==W-1;
                        if(bad&&i==4322)t.eol=1;
                        t.sample=pixel(test,i++);
                        stall=(seed%9==0)?2:1;
                    }else --stall;
                }else if(short_frame||bad) t.cancel=1;
                else t.commit=1;
            }
            if(drop)t.link=!(i>41000&&i<72500);
            else t.link=1;
            t.bars=test==8&&i>80000&&i<100000;
            pulse(!full,!starve,test!=8);
            if(sysedge&&(t.commit||t.cancel))break;
        }
        if(short_frame||bad)aborts++;
        if(!starve)idle(4800);
        if(test==8){
            need(t.overruns>0&&t.skipped>0,"unexercised overflow");
            held=t.skipped;
            std::printf("before reset commits=%u rejected=%u fifo_overruns=%u published=%u skipped=%u\n",
              t.commits,t.rejects,t.overruns,t.published,held);
            t.rst=1;idle(232);t.rst=0;live=0;
        }
        ++frames;
    }
    idle(34000000);
    std::printf("frames=%u cycles=%llu words=%llu tx_bytes=%llu FCS=%llu cut_by_link=%llu "
                "pix_cycles=%llu active=%llu oracle=%llu aged=%u\n",frames,(U)ticks,(U)words,(U)byte,
                (U)good,(U)broken,(U)video,(U)active,(U)verified,aged);
    need(t.commits==3&&t.overruns==0&&held>0&&aged&&!t.live&&broken>0&&good>10000&&verified>2500000,"coverage");
    t.final();std::puts("PASS all cycles");
    return 0;
}
