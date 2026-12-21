// Fixed-length, local binary pipe. No COM, network or device access.
#include "Vtb_tile_search_v10.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include <algorithm>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
double sc_time_stamp(){return 0.;}
static uint32_t advance(uint32_t x){x^=x<<13;x^=x>>17;x^=x<<5;return x;}

int main(int argc,char**argv) {
    Verilated::commandArgs(argc,argv);
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);
    _setmode(_fileno(stdout),_O_BINARY);
#endif
    constexpr uint32_t W=TEST_W,H=TEST_H,N=W*H,T=N/64;
    std::vector<uint8_t> raw(4*N);
    std::vector<uint16_t> mean(T);
    std::vector<uint8_t> mask(T);
    Vtb_tile_search_v10 d;
    auto tick=[&](){d.clk=0;d.eval();d.clk=1;d.eval();};
    auto reset=[&](){
        d.rst_n=0;d.wr=d.in_s=d.in_e=d.in_v=0;
        for(int i=0;i<4;i++)tick();
        d.rst_n=1;tick();
    };
    reset();
    uint32_t a[16];
    while(true){
        size_t size=fread(a,1,sizeof(a),stdin);
        if(!size && feof(stdin)) break;
        if(size!=sizeof(a) || a[0]!=N || fread(raw.data(),1,4*N,stdin)!=4*N) return 2;
        uint32_t id=a[1],state=a[3];
        if(a[15])reset();
        d.in_s=d.in_e=d.in_v=0; d.wr=1;d.epoch=a[2];d.frame_id=id;
        d.ok=a[4]; d.a=a[5]&0xffffff;d.b=a[6]&0xffffff;d.c=a[7];
        d.minimum=a[8];d.floor_q=a[9];d.margin=a[10];d.middle=a[11];d.width=a[12];
        tick(); d.wr=0; tick();
        unsigned i=0,j=0,k=0,hits=0,cycle=0,last=0;
        uint32_t result[32]={};
        auto code=[&](unsigned j){return raw[2*j]+(raw[2*j+1]<<8);};
        bool seen=false;
        while(cycle<4*N+200000){
            state=advance(state);
            d.in_v=i<N && (state&3)!=3;
            d.in_s=d.in_v && i==0;
            d.in_e=d.in_v && (i%W==W-1 || (a[13] && i+1==a[13]));
            d.q=d.in_v?code(i):0xffff;
            d.conf=d.in_v?raw[2*N+i]:0;
            d.luma=d.in_v?raw[3*N+i]:0;
            i+=d.in_v;
            tick();cycle++;
            if(i==N && !last)last=cycle;
            if(d.pg_v){
                if(j>=N || d.pg_q!=code(j) || d.pg_s!=(j==0) || d.pg_id!=id ||
                   (!a[13] && d.pg_e!=(j%W==W-1)))return 3;
                ++j;
                if(j==3){
                    // Challenge SOF shadowing. Future values must be ignored.
                    d.ok=!d.ok; d.width=0; d.middle^=255;d.margin=0;d.minimum=6144;d.floor_q=0;
                    d.epoch^=0xffff;d.frame_id=0;
                }
            }
            if(d.tile_v){
                if(k>=T || d.tile_s!=(k==0) || d.tile_e!=(k%(W/8)==W/8-1))return 4;
                mean[k]=d.mean;mask[k]=d.hit;hits+=d.hit;++k;
            }
            if(!d.done && d.hints) return 5;
            if(a[14] && i==a[14]) {reset();result[0]=id;result[1]=1;seen=true;break;}
            if(d.done){
                if(i!=N || j!=N || k!=T || hits!=d.count || d.tag_id!=id ||
                   d.tag_epoch!=a[2] || (d.errors && d.hints))return 6;
                result[0]=id;result[2]=cycle;result[3]=cycle-last;result[4]=d.errors;
                result[5]=d.hints;result[6]=hits;result[7]=j;
                for(int v=0;v<4;v++){
                    auto readxy=[&](uint64_t x){return uint32_t((x>>(12*v))&4095);};
                    result[8+5*v]=readxy(d.x0);result[9+5*v]=readxy(d.y0);
                    result[10+5*v]=readxy(d.x1);result[11+5*v]=readxy(d.y1);
                    unsigned shift=20*v,word=shift/32,off=shift%32;
                    uint64_t wide=d.area[word];
                    if(word<2)wide|=uint64_t(d.area[word+1])<<32;
                    result[12+5*v]=(wide>>off)&0xfffff;
                }
                seen=true;break;
            }
        }
        if(!seen)return 7;
        for(int i=0;i<4;i++){tick();if(d.done || d.tile_v || d.hints)return 8;}
        if(fwrite(result,1,sizeof(result),stdout)!=sizeof(result))return 9;
        if(!result[1] && (fwrite(mean.data(),2,T,stdout)!=T || fwrite(mask.data(),1,T,stdout)!=T))return 10;
        fflush(stdout);
    }
    d.final();
    return 0;
}
