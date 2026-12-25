// Cross-clock physical byte test. No real Ethernet or live images.
#include "Vtb_pace_v10.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iostream>
#include <memory>
#include <algorithm>
#include <stdexcept>
#include <vector>
using U=uint64_t;
using raster=std::array<unsigned,1601>;
static U stamp;
double sc_time_stamp(){return double(stamp);}
static void need(bool ok,const char *why){
    if(!ok)throw std::runtime_error(why);
}
struct Monitor{
    U begin=0,count=0;
    int bytes=0,frames=0,peak=0,fast=0,steady=0;
    bool active=false;
    std::deque<uint8_t> pending;
    void sample(bool en,uint8_t octet,U t){
        if(!en){
            if(active){need(bytes==1494,"frame length");frames++;}
            active=false;
            return;
        }
        if(!active){
            if(begin){
                need(t-begin>=1506,"short IFG");
                fast+=t-begin<2000;
                steady+=t-begin==2464;
            }
            active=true;begin=t;bytes=0;
        }
        pending.push_back(octet);bytes++;count++;
        peak=std::max(peak,int(pending.size()));
    }
};
static void load(std::array<raster,4>& input,const char* file){
    std::ifstream f(file);
    for(int j=0;j<4;j++){
        for(int i=0;i<1601;i++)need(bool(f>>input[j][i]),"bad ticks");
    }
    std::string end;
    need(bool(f>>end) && end=="END","trailing data");
}
int main(int argc,char** argv){
    try{
        need(argc==4,"args");
        int phase=std::atoi(argv[2]),bad=std::atoi(argv[3]);
        need(phase>=0 && phase<27 && bad>=0 && bad<=1,"options");
        std::array<raster,4> in;
        load(in,argv[1]);
        VerilatedContext sim;sim.threads(1);
        auto p=std::make_unique<Vtb_pace_v10>(&sim);
        auto &t=*p;
        t.clk=0;t.tx=0;t.link=1;t.rst=1;t.launch=0;t.commit=0;t.cancel=0;
        t.valid=0;t.sof=0;t.eol=0;t.sample=0;t.fid=0;t.eval();
        U tx=phase,clk=0,tx_ticks=0,sys_ticks=0;
        unsigned sent=0,peak=0,drain=0;
        Monitor ref,now;
        const int period=899517;
        const unsigned total=640*480;
        while(sys_ticks<4u*period+80000u){
            stamp=std::min(tx,clk);
            bool a=clk==stamp,b=tx==stamp;
            if(a){
                int tick=int(sys_ticks)-20;
                int j=tick/period;
                unsigned x=tick%period;
                t.rst=tick<0;t.fid=0xfffffffeu+unsigned(j);
                t.launch=t.valid=t.sof=t.eol=t.commit=t.cancel=0;
                if(tick>=0 && j<4){
                    if(x==0){sent=0;t.launch=1;}
                    if(sent<total && x==in[j][sent/192]-(191u-sent%192u)){
                        t.valid=1;t.sof=sent==0;t.eol=sent%640==639;
                        if(bad && j==1 && sent==537)t.eol=1;
                        t.sample=(0x4a724d3d29b674ULL*(1+sent)^0x5ee86ed70e71U*t.fid)&0xffffffffffffffULL;
                        sent++;
                    }
                    if(x==in[j][1600]){
                        need(sent==total,"wrong raster");
                        if(bad && j==2)t.cancel=1;
                        else t.commit=1;
                    }
                }
            }
            t.eval();
            if(!t.rst)need(!t.fault,"bad start");
            t.clk=a;t.tx=b;t.eval();
            if(!t.rst){
                need(!t.unequal,"transaction mismatch");
                need(t.slots<=32,"pointer went backward");
                peak=std::max(peak,unsigned(t.slots));
                if(b){
                    ref.sample(t.before_en,t.prior,tx_ticks);
                    now.sample(t.after_en,t.updated,tx_ticks);
                    drain+=t.drain;
                    while(!ref.pending.empty() && !now.pending.empty()){
                        need(ref.pending.front()==now.pending.front(),"different packet bytes");
                        ref.pending.pop_front(); now.pending.pop_front();
                    }
                    need(ref.pending.size()+now.pending.size()<=32*1494,"unexpected backlog");
                }
            }
            t.clk=0;t.tx=0;t.eval();
            if(a){clk+=125;sys_ticks++;}
            if(b){tx+=27;tx_ticks++;}
        }
        const int packets=bad?1600*2+2+1599:6400;
        need(!t.overruns && t.commits==unsigned(bad?2:4) && t.rejects==unsigned(bad?2:0),"commit or overflow");
        need(now.frames==packets && ref.frames==packets,"packet or terminal count");
        need(now.pending.empty() && ref.pending.empty() && now.count==ref.count &&
             now.count==1494u*packets,"unfinished frame");
        need(peak<=27 && now.fast*5<ref.fast && now.steady>packets/2 && drain,"ineffective pacing");
        std::cout<<"PASS "<<phase<<" "<<bad<<" "<<packets<<" "<<now.count<<" "<<peak<<" "
                 <<ref.fast<<" "<<now.fast<<" "<<now.steady<<" "<<ref.peak<<" "<<drain<<"\n";
        t.final();return 0;
    }catch(const std::exception &a){
        std::cerr<<"FAIL "<<stamp<<" "<<a.what()<<"\n";return 1;
    }
}
