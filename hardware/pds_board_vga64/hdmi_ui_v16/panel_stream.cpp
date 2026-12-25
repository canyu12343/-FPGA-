// No internal signal pokes. Asynchronous write and scan clocks count every
// cycle through the actual mailbox, with one short write and two good ones.
#include "Vcontest_view_v11.h"
#include "verilated.h"
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <fstream>
#include <vector>
#include <cstdint>
#include <stdexcept>
#include <cstdio>

// Older MinGW Verilator headers reference this even without delays.
double sc_time_stamp(){return 0.;}

template<class T> std::vector<T> load_words(const char* name,int total){
    std::vector<T> words(total);
    std::ifstream f(name,std::ios::binary);
    if(!f.read(reinterpret_cast<char*>(words.data()),total*sizeof(T)) || f.peek()!=EOF)
        throw std::runtime_error(name);
    return words;
}
static const int R=1650*750;
int main(int argc,char** argv){
    VerilatedContext context;
    context.threads(1);
    context.commandArgs(argc,argv);
    Vcontest_view_v11 dut(&context);
    auto cells=load_words<uint16_t>("sample.bin",76800);
    auto vector=load_words<uint32_t>("words.bin",12);
    const int hz=argc==2 ? std::atoi(argv[1]) : 0;
    if(hz && hz!=30 && hz!=42 && hz!=60)return 4;
    const int frames=hz ? 76 : 3;
    auto images=load_words<uint32_t>("images.bin",921600*(hz?5:3));
    dut.clk=dut.pix=dut.commit=dut.abort_frame=dut.valid=dut.launch=dut.bars=0;
    dut.prst=dut.rst=1;
    dut.confidence=0;dut.luma=0;dut.disparity=0;
    auto write=[&](){dut.clk=1;dut.eval();dut.clk=0;dut.eval();};
    auto scan=[&](){dut.pix=1;dut.eval();dut.pix=0;dut.eval();};
    for(int i=0;i<8;++i){write();scan();}
    dut.rst=dut.prst=0;
    int wc=0;
    int active=0,seq=0;
    const int stride=hz ? 27000000/hz : 450000;
    for(int i=0;i<=frames*R;++i){
        // 27 and 74.25 MHz, with a non-coincident relative phase.
        if((i*4+2)/11!=((i+1)*4+2)/11){
            // First and final incomplete writes exercise the reject path.
            int f=hz ? seq : i/R;
            dut.valid=dut.launch=dut.commit=0;
            if(wc==0 || wc==67)dut.launch=1;
            if(wc>=1 && wc<66)dut.valid=1;
            if(wc==66)dut.commit=1;
            if(wc==68+307200)dut.commit=1;
            int v=wc-68;
            if(v>=0 && v<307200){
                const int cell=((v/640)>>1)*320+((v%640)>>1);
                auto word=cells[cell];
                int bin=word>>4;
                dut.valid=1;
                dut.luma=(word&15)*17;
                dut.confidence=bin ? 0x42 : 0;
                dut.disparity=(bin==0 ? 0 : bin<17 ? (bin-1)*64+32 :
                               bin<25 ? (bin-13)*256+128 : (bin-19)*512+256);
            }
            if(f>=(hz?hz+1:2))dut.commit=dut.valid=dut.launch=0;
            for(int k=0;k<6;++k)dut.certificate[k]=vector[6*(f&1)+k];
            write();
            if(++wc==stride){wc=0;++seq;}
        }
        scan();

        if(i<1)continue;
        int p=i-1;
        int x=p%1650,y=(p%R)/1650,f=p/R;
        bool visible=x<1280 && y<720;
        if(dut.hs!=(x>=1390 && x<1430) || dut.vs!=(y>=725 && y<730) || dut.de!=visible){
            std::fprintf(stderr,"sync at %d %d %d\n",f,x,y);return 1;
        }
        // The oracle knows the source cadence and scan raster, not any DUT
        // state. Alternate valid and rejected certificates at every handoff.
        int ref=f;
        if(hz){
            int seen=std::min(hz,(f*450000-307300)/stride);
            ref=(f==0 || f>=74) ? 0 : 1+(seen&1)+(f>=61 ? 2 : 0);
        }
        uint32_t expected=visible ? images[ref*921600+y*1280+x] : 0;
        if(dut.rgb!=expected){
            std::fprintf(stderr,"RGB[%d,%d,%d] actual %06x expected %06x live %d published %d\n",
                f,x,y,dut.rgb,expected,dut.live,dut.published);
            return 2;
        }
        active+=visible;
        if(x==1649 && y==749)std::cout<<"PASS raster "<<f<<" active "<<active<<std::endl;
    }
    if(hz){
        if(dut.published!=hz+1 || dut.skipped!=hz+1 || active!=frames*921600 || dut.live)return 3;
        std::cout<<"PASS async full scan "<<hz<<" FPS "<<R*frames<<" cycles "<<active
                 <<" pixels, fresh to stale"<<std::endl;
    }else{
        if(dut.published!=2 || dut.skipped!=2 || active!=2764800 || !dut.live)return 3;
        std::cout<<"PASS async full scan 3712500 clocks 2764800 active RGB, two good two dropped"<<std::endl;
    }
    dut.final();
    return 0;
}
