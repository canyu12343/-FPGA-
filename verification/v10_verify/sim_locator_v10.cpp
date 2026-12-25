// Input is the captured hardware output. No stereo, point fitting or labels.
#include "Vtb_locator_v10.h"
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <vector>
#include <fstream>
#include <iostream>
#include <string>
double sc_time_stamp() {return 0.;}
int main(int argc, char **argv) {
    Verilated::commandArgs(argc,argv);
    Vtb_locator_v10 t;
    if(argc!=2) return 1;
    std::ifstream manifest(argv[1]);
    if(!manifest) return 2;
    auto tick=[&](){t.clk=0;t.eval();t.clk=1;t.eval();};
    t.rst_n=0; t.wr=t.valid=t.sof=t.eol=0;
    for(int i=0;i<6;i++) tick();
    t.rst_n=1;
    for(int i=0;i<3;i++) tick();
    constexpr unsigned W=TEST_W,H=TEST_H,N=W*H;
    unsigned id,mode,gap,area;
    int a,b,c,margin;
    std::string source,expect;
    std::vector<uint8_t> raw(5*N),gold(N);
    unsigned tested=0;
    while(manifest>>id>>source>>expect>>mode>>a>>b>>c>>margin>>area>>gap){
        std::ifstream stream(source,std::ios::binary),ref(expect,std::ios::binary);
        if(!stream.read((char*)raw.data(),raw.size()) || !ref.read((char*)gold.data(),gold.size())) return 3;
        auto q=[&](int j){return raw[2*N+2*j]+(raw[2*N+2*j+1]<<8);};
        t.wr=1; t.mode=mode;t.a=a&0xffffff;t.b=b&0xffffff;t.c=c;t.margin=margin;t.min_area=area;
        tick(); t.wr=0; tick();
        uint32_t state=gap;
        unsigned i=0,j=0,hits=0,cycle=0,last=0;bool seen=false;
        while(cycle<3*N+2000000) {
            state^=state<<13;state^=state>>17;state^=state<<5;
            t.valid=i<N && (state&3)!=3;
            t.sof=t.valid && i==0;
            t.eol=t.valid && i%W==W-1;
            t.q=t.valid?q(i):0xffff;
            t.conf=t.valid?raw[4*N+i]:0;
            i+=t.valid;
            if(i==N && !last) last=cycle+1;
            tick(); ++cycle;
            if(t.fg_v) {
                if(j>=N || t.fg_s!=(j==0) || t.fg_e!=(j%W==W-1) || t.out_q!=q(j) || t.hit!=gold[j]) {
                    fprintf(stderr,"FAIL %u pixel %u sof %d eol %d expected Q6 %d hit %d got %d hit %d\n",
                        id,j,t.fg_s,t.fg_e,j<N?q(j):-1,j<N?gold[j]:-1,t.out_q,t.hit); return 4;
                }
                ++j; hits+=t.hit;
            }
            if(t.done) {
                if(i!=N || j!=N || t.invalid!=!!t.errors || t.accepted==t.invalid ||
                   (t.invalid && (t.found || t.mask)) || t.fg_count!=hits) {
                    fprintf(stderr,"FAIL %u n=%u j=%u count=%u/%u flags=%u\n",id,i,j,hits,t.fg_count,t.errors);
                    return 5;
                }
                printf("id=%u valid=%u error=%u mask=%u x0=%u y0=%u x1=%u y1=%u X=%d Y=%d Z=%d "
                       "flags=%u found=%u area=%u foreground=%u labels=%u joins=%u cycles=%u drain=%u\n",
                       id,t.accepted,t.invalid,t.mask,t.x0,t.y0,t.x1,t.y1,int32_t(t.X),int32_t(t.Y),int32_t(t.Z),
                       t.errors,t.found,t.area,hits,t.allocated,t.joins,cycle,cycle-last);
                fflush(stdout);seen=true;break;
            }
        }
        if(!seen) return 6;
        for(int k=0;k<4;k++){tick();if(t.done || t.fg_v)return 7;}
        ++tested;
    }
    t.final();
    return (manifest.eof() && tested)?0:8;
}
