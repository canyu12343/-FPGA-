// Public pins only. The display clock is 11/4 of the 27 MHz write clock.
// The source files are produced strictly by the matching offline RTL tests.
#include "Vcontest_view_v11.h"
#include "verilated.h"
#include <algorithm>
#include <fstream>
#include <vector>
#include <iostream>
#include <cstdint>
#include <stdexcept>

double sc_time_stamp() { return 0.; }
using Word=std::uint32_t;
constexpr int N=640*480, SCREEN=1280*720, SCAN=1650*750;
struct Deposit {
    int transfer,tag;
    Word cert[6];
    std::vector<Word> pixels;
};
void load(std::istream &f,Word *dst,std::size_t n) {
    if(!f.read(reinterpret_cast<char*>(dst),n*sizeof(Word)))throw std::runtime_error("fixture size");
}
void run(const int trial,VerilatedContext &ctx) {
    std::string root="row"+std::to_string(trial);
    std::ifstream schedule(root+".txt"),data(root+".bin",std::ios::binary);
    if(!schedule || !data)throw std::runtime_error("missing fixture");
    int n=0,ticks=0;
    schedule>>n>>ticks;
    if(n<4 || n>5 || ticks<5 || ticks>25)throw std::runtime_error("test plan");
    std::vector<Deposit> ev(n);
    int last=0;
    for(auto &p:ev) {
        schedule>>p.transfer>>p.tag;
        if(!schedule || p.transfer-last<N+5)throw std::runtime_error("write overlap");
        last=p.transfer;
        load(data,p.cert,6);
        p.pixels.resize(N);
        load(data,p.pixels.data(),N);
    }
    if(data.peek()!=EOF)throw std::runtime_error("excess bytes");
    std::vector<int> reference(ticks);
    for(int &item:reference) {
        if(!(schedule>>item) || item<0 || item>n)throw std::runtime_error("frame index");
    }
    std::ifstream atlas(root+".rgb",std::ios::binary);
    std::vector<Word> images((n+1)*SCREEN);
    load(atlas,images.data(),images.size());
    if(atlas.peek()!=EOF)throw std::runtime_error("excess RGB");
    Vcontest_view_v11 dut(&ctx);
    auto write=[&](){dut.clk=1;dut.eval();dut.clk=0;dut.eval();};
    auto scan=[&](){dut.pix=1;dut.eval();dut.pix=0;dut.eval();};
    dut.clk=dut.pix=dut.commit=dut.abort_frame=dut.valid=dut.launch=dut.bars=0;
    dut.prst=dut.rst=1;
    dut.confidence=0;dut.luma=0;dut.disparity=0;
    for(int k=0;k<6;k++) dut.certificate[k]=0;
    for(int i=0;i<8;i++){write();scan();}
    dut.rst=dut.prst=0;
    int wc=0,entry=0,visible=0,previous=0;
    std::vector<Word> samples(SCREEN);
    std::ofstream result(root+".out",std::ios::binary);
    // Alternate the relative clock phase. No injection of internal state.
    const int phase=(trial*3+2)%11;
    for(int cycle=0;cycle<=ticks*SCAN;++cycle) {
        if((4*cycle+phase)/11!=(4*cycle+4+phase)/11) {
            ++wc;
            dut.launch=dut.valid=dut.commit=0;
            if(entry<n) {
                const auto &p=ev[entry];
                const int delta=wc-p.transfer;
                dut.launch=(delta==-N-1);
                if(delta>=-N && delta<0) {
                    const Word value=p.pixels[N+delta];
                    dut.valid=1;
                    dut.luma=value&255;
                    dut.disparity=(value>>8)&65535;
                    dut.confidence=value>>24;
                }
                if(delta==0) {
                    for(int k=0;k<6;k++)dut.certificate[k]=p.cert[k];
                    dut.commit=1;
                    ++entry;
                }
            }
            write();
        }
        scan();
        if(!cycle)continue;
        const int i=cycle-1,f=i/SCAN,x=i%1650,y=(i%SCAN)/1650;
        const int ref=reference[f];
        const bool lit=x<1280 && y<720;
        if(dut.hs!=(x>=1390 && x<1430) || dut.vs!=(y>=725 && y<730) || dut.de!=lit)
            throw std::runtime_error("video timing");
        const Word expected=lit?images[ref*SCREEN+y*1280+x]:0;
        if(dut.rgb!=expected) {
            std::cerr<<"mismatch trial="<<trial<<" scan="<<f<<" ref="<<ref<<" x="<<x<<" y="<<y
                     <<" expected="<<std::hex<<expected<<" actual="<<dut.rgb<<std::dec<<std::endl;
            throw std::runtime_error("mixed frame or wrong mapping");
        }
        if(lit) {
            ++visible;
            if(ref!=previous)samples[y*1280+x]=dut.rgb;
        }
        if(x==1649 && y==749 && ref!=previous) {
            if(ref!=previous+1)throw std::runtime_error("lost publication");
            result.write(reinterpret_cast<const char*>(samples.data()),SCREEN*sizeof(Word));
            previous=ref;
        }
    }
    if(entry!=n || dut.published!=Word(n) || dut.skipped || visible!=ticks*SCREEN || previous!=n ||
            !result.good() || !dut.live)throw std::runtime_error("bank fail");
    dut.final();
    std::cout<<"PASS wire "<<trial<<" frames "<<n<<" scans "<<ticks<<" pixels "<<visible<<std::endl;
}

int main(int argc,char **argv) {
    VerilatedContext ctx;
    ctx.threads(1);
    ctx.commandArgs(argc,argv);
    try {
        for(int i=0;i<8;i++)run(i,ctx);
    } catch(const std::exception &err) {
        std::cerr<<err.what()<<std::endl;
        return 1;
    }
    return 0;
}
