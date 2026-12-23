// Public pins only. Compare every clock including blanking against the
// independent RGB565 and UI reference. Two-stage camera RAM read latency.
#include "Vlive_scan.h"
#include "verilated.h"
#include <fstream>
#include <vector>
#include <cstdint>
#include <stdexcept>
#include <cstdio>
double sc_time_stamp(){return 0.;}

template<class T> std::vector<T> read_exact(const char* path,int size){
    std::ifstream f(path,std::ios::binary);
    std::vector<T> data(size);
    if(!f.read(reinterpret_cast<char*>(data.data()),size*sizeof(T)) || f.peek()!=EOF)
        throw std::runtime_error(path);
    return data;
}

int main(int argc,char** argv){
    constexpr int R=1650*750,W=1280*720,N=65,C=320*240;
    VerilatedContext context;
    context.threads(1);context.commandArgs(argc,argv);
    Vlive_scan d(&context);
    auto eyes=read_exact<uint16_t>("eyes.bin",C*4);
    auto frames=read_exact<uint32_t>("frames.bin",W*7);
    d.pix=0;d.reset=1;d.ll=d.rl=d.lt=d.rt=0;d.request=0;d.l=d.r=0;
    for(int n=0;n<8;++n){d.pix=0;d.eval();d.pix=1;d.eval();}
    d.reset=0;
    int a[2]={0,0},visible=0;
    for(int t=0;t<N*R+2;++t){
        int q=t%R,f=t/R,x=q%1650,y=q/1650;
        bool other=f==61;
        if(!q){
            d.ll=f!=0 && f!=62;d.rl=f!=0 && f!=63;
            if(d.ll && f%2) d.lt=!d.lt;
            if(d.rl && ((f-1)*42)%60<42) d.rt=!d.rt;
            d.request=(f==61 ? 2 : 0);
        }
        int base=other ? C*2 : 0;
        d.pix=0;
        d.l=eyes[base+a[t%2]];d.r=eyes[base+C+a[t%2]];
        d.eval();
        int addr=(x<1280 && y>=120 && y<600) ? (y-120)/2*320+(x%640)/2 : 0;
        if(d.blank!=(q==R-1) || d.read_addr!=addr){
            std::printf("Address at %d %d %d: got %d wanted %d\n",f,x,y,d.read_addr,addr);return 1;
        }
        a[t%2]=addr;
        d.pix=1;d.eval();
        if(d.frame_toggle!=((t+1)/R%2)) return 2;
        if(t<2)continue;
        q=(t-2)%R;f=(t-2)/R;x=q%1650;y=q/1650;
        const bool de=x<1280 && y<720;
        const int ref=f==0 ? 0 : f<60 ? 1 : f-58;
        const uint32_t rgb=de ? frames[ref*W+y*1280+x] : 0;
        const uint32_t wanted=(rgb<<3)|(de<<2)|((x>=1390 && x<1430)<<1)|(y>=725 && y<730);
        if(d.pixels!=wanted){
            std::printf("Mismatch in scan %d, (%d,%d) actual %06x/%d expected %06x/%d\n",
                f,x,y,d.pixels>>3,d.pixels&7,wanted>>3,wanted&7);return 3;
        }
        visible+=int(de);
    }
    d.final();
    if(visible!=W*N)return 4;
    std::printf("PASS %d scans, %d visible RGB pixels, %d timing cycles\n",N,visible,N*R);
    return 0;
}
