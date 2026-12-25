// Functional subchain driver. Synthetic disparity and confidence on stdin only.
// stdout has exactly 8 x (36 little-endian words + 1599 x 64 bytes of XYZ8).
#include "Vtb_surface_replay.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
#include <vector>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

double sc_time_stamp() { return 0.; }
constexpr unsigned W=640, N=W*480, packets=1599, span=147;

int main(int argc, char**) {
    if (argc!=1) return 2;
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    VerilatedContext ctx;
    ctx.threads(1);
    Vtb_surface_replay u(&ctx);
    std::vector<uint8_t> input(3*N), output(64*packets);
    auto code=[&](unsigned p)->uint32_t {
        const auto* ptr=input.data()+3*p;
        return ptr[0]+(uint32_t(ptr[1])<<8)+(uint32_t(ptr[2])<<16);
    };
    auto tick=[&](){u.clk=1;u.eval();u.clk=0;u.eval();};
    u.clk=0;u.rst=1;u.in_valid=u.in_sof=u.in_eol=0;
    u.pixel=u.launch=u.busy=u.packet_no=u.phase=u.payload=0;
    for (unsigned i=0;i<8;++i) tick();
    u.rst=0;
    for (unsigned shot=0;shot<8;++shot) {
        if(fread(input.data(),1,input.size(),stdin)!=input.size())return 3;
        uint32_t row[36]={};
        unsigned tx=0,rd=0;
        for(unsigned t=0;t<N+90000;++t) {
            bool valid=t<N;
            u.in_valid=valid;u.in_sof=t==0;u.in_eol=valid&&t%W==W-1;
            u.pixel=valid ? code(t) : 0;
            unsigned group=t/span,pos=t%span;
            u.launch=group<packets && !pos;
            u.busy=group<packets && pos;
            u.packet_no=group;
            u.phase=pos ? pos-1 : 0;
            u.eval();
            if (u.request!=(u.busy&&pos>=9&&pos<41))return 4;
            if(u.request){
                if (u.address>=192)return 5;
                u.payload=code(192*group+u.address);
                rd++;
            }
            if(u.busy&&pos>=83)output[tx++]=u.octet;
            tick();
            if (!u.done)continue;
            if(t<N-1 || !u.safe || u.error || rd!=32*packets || tx!=output.size())return 6;
            row[0]=t+1;
            row[1]=u.present;
            row[2]=u.components;
            row[3]=u.foreground;
            row[4]=u.strips;
            row[5]=u.checksum;
            row[6]=shot;
            row[7]=0x58393900;
            for(unsigned i=0;i<4;++i) {
                const unsigned o=8+7*i, n=12*i;
                row[o]=(u.xx0>>n)&4095;
                row[o+1]=(u.yy0>>n)&4095;
                row[o+2]=(u.xx1>>n)&4095;
                row[o+3]=(u.yy1>>n)&4095;
                row[o+4]=u.mx[i];
                row[o+5]=u.my[i];
                row[o+6]=u.mz[i];
            }
            break;
        }
        if(!row[0])return 7;
        if(fwrite(row,sizeof(uint32_t),36,stdout)!=36 ||
           fwrite(output.data(),1,output.size(),stdout)!=output.size())return 8;
        u.in_valid=u.in_sof=u.in_eol=0;
        for(unsigned j=0;j<32;++j) {tick();if(u.done)return 9;}
    }
    u.final();
    if(getchar()!=EOF)return 10;
    return fflush(stdout)!=0;
}
