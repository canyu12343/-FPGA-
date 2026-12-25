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
// Expected payload comes directly from the deterministic source tuples.
// No cut-through, missing witness or early terminal can pass this checker.
static U pattern(unsigned ix,uint32_t id){
    return (0x4a724d3d29b674ULL*(1+ix) ^0x5ee86ed70e71ULL*id)&0xffffffffffffffULL;
}
static uint32_t crcnext(uint32_t c,uint8_t oct){
    c ^= oct;
    for(int i=0;i<8;++i)c=(c>>1)^(0xedb88320u & (0u-(c&1u)));
    return c;
}
struct Monitor{
    U begin=0,count=0;
    int bytes=0,frames=0,fast=0,steady=0,j=0,partial=0;
    unsigned index=0;
    uint32_t running=0xffffffffU;
    bool active=false,packed=false,interrupt=false;
    std::array<uint8_t,1494> data;
    std::array<uint8_t,50> pre;
    bool have=false;
    uint32_t val(unsigned k,unsigned n){
        uint32_t a=0;
        for(unsigned l=0;l<n;l++)a=(a<<8)|data[k+l];
        return a;
    }
    void verify(){
        const uint32_t id=0xfffffffeu+unsigned(j);
        const unsigned width=packed?256:192;
        const unsigned blocks=640*480/width;
        const bool final=index==blocks-1;
        const unsigned want=!interrupt || (j!=1 && j!=2)?blocks:(j==1?2:blocks-1);
        need(j<4 && index<want,"transaction leak");
        need(val(50,4)==(packed?0x4f535231u:0x4f534339u),"wire identity");
        need(val(54,4)==id&&val(58,2)==index&&val(60,2)==blocks,"wire order");
        need(val(62,2)==640&&val(64,2)==480&&val(66,4)==0&&val(70,2)==89&&val(72,2)==(id&65535),"geometry");
        need(data[78]==(12+final)&&data[79]==6&&data[80]==(packed?21:7)&&data[81]==(packed?3:2),"version");
        for(unsigned a=82;a<146;a+=4)
            need(val(a,4)==(final?id^0xac73225bu:0u),"terminal certificate");
        for(int k=0;k<50;k++){
            if(!have)pre[k]=data[k];else need(pre[k]==data[k],"changing prefix");
        }
        have=true;
        unsigned pos=146;
        for(unsigned k=0;k<width;k++){
            U value=pattern(index*width+k,id);
            for(unsigned a=0;a<7;a++){
                uint8_t z=value>>(8*a);
                running=crcnext(running,z);
                if(!packed || (a!=2&&a!=3))need(data[pos++]==z,"tuple mismatch");
            }
            if(packed && k%4==3)need(data[pos++]==uint8_t(value>>24),"witness mismatch");
        }
        need(pos==1490,"pixel length");
        need(val(74,4)==(final?~running:0),"wrong physical 56-bit frame CRC");
        uint32_t eth=0xffffffffU;
        for(unsigned k=8;k<1490;k++)eth=crcnext(eth,data[k]);
        for(unsigned k=0;k<4;k++)need(data[1490+k]==uint8_t((~eth)>>(8*k)),"FCS");
        if(++index==want){
            index=0;running=0xffffffffU;j++;
            if(!final)partial++;
        }
    }
    void sample(bool en,uint8_t octet,U t){
        if(!en){
            if(active){need(bytes==1494,"length");verify();frames++;}
            active=false;return;
        }
        if(!active){
            if(begin){
                need(t-begin>=1506,"short IFG");
                fast+=t-begin<2000;
                steady+=t-begin==3220;
            }
            active=true;begin=t;bytes=0;
        }
        need(bytes<1494,"too long");
        data[bytes++]=octet;count++;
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
        Monitor ref,now; now.packed=true;ref.interrupt=now.interrupt=bad;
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
                }
            }
            t.clk=0;t.tx=0;t.eval();
            if(a){clk+=125;sys_ticks++;}
            if(b){tx+=27;tx_ticks++;}
        }
        const int old_num=bad?4801:6400,new_num=bad?3601:4800;
        need(!t.overruns && t.commits==unsigned(bad?2:4) && t.rejects==unsigned(bad?2:0),"commit or overflow");
        need(ref.frames==old_num && now.frames==new_num && now.j==4 && ref.j==4,"frame or terminal count");
        need(ref.have && now.have && now.pre==ref.pre && !ref.active && !now.active,"MAC binding");
        need(now.partial==bad*2 && ref.partial==bad*2,"incomplete frames");
        need(peak<=28,"queue headroom");
        std::cout<<"PASS "<<phase<<" "<<bad<<" "<<now.frames<<" "<<now.count<<" "<<peak<<" "
                 <<ref.frames<<" "<<now.fast<<" "<<now.steady<<" "<<now.partial<<" "<<drain<<"\n";
        t.final();return 0;
    }catch(const std::exception &a){
        std::cerr<<"FAIL "<<stamp<<" "<<a.what()<<"\n";return 1;
    }
}
