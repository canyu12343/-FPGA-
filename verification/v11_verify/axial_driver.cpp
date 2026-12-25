// Drive only precomputed synthetic VGA inputs. Expected flag in input byte 7.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <fcntl.h>
#include <io.h>
#include "Vaxial_support_v11.h"
using Pixel=std::uint64_t;
static constexpr int W=640, H=480, N=W*H, D=4*W+4;
static constexpr Pixel flag=Pixel(1)<<48, low=flag*256-1;
static std::vector<Pixel> samples(N);
static unsigned seed=112233;
static std::uint64_t ticks=0;
double sc_time_stamp(){return static_cast<double>(ticks);}
static int vectors=0;
static void demand(bool cond,int id,int i){
    if(!cond){
        std::fprintf(stderr,"check %d failed at %d:%d tick %llu\n",id,vectors,i,
                    static_cast<unsigned long long>(ticks));
        std::exit(3);
    }
}
static unsigned rng(){
    seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;
    return seed;
}
struct Run{
    Vaxial_support_v11 f;
    int in=0,out=0,budget=0;
    bool sent=false,queued=false;
    void edge(){
        f.clk=0;f.eval();f.clk=1;f.eval();++ticks;
    }
    void mark(int bit){
        f.rst=bit==0;f.launch=bit==1;f.accept=bit==2;f.cancel=bit==3;
        f.valid=0;f.first=0;f.eol=0;
        edge();
        demand(!f.send&&!f.fault&&!f.send_eol&&!f.send_first,1,0);
        f.rst=f.launch=f.accept=f.cancel=0;
        queued=sent=false;in=out=budget=0;
    }
    void cycle(bool v,int bad=-1){
        f.valid=v;
        f.pixel=v?(samples[in]&low):rng();
        f.first=v && in==0;f.eol=v && in%W==W-1;
        if(bad==0)f.first^=1;
        if(bad==1)f.eol^=1;
        if(bad==2)f.pixel^=flag;
        if(bad==3)f.pixel=(f.pixel&~(Pixel(65535)<<32))|(Pixel(6144)<<32);
        if(bad==4)f.valid=1;
        bool next=f.valid&&bad<0;
        bool flush=in==N;
        if(next)++in;
        if(next||flush)++budget;
        edge();
        if(bad>=0){
            demand(f.fault,2,in);
            f.valid=0;
            for(int j=0;j<8;j++){edge();demand(!f.send&&f.fault,3,in);}
            return;
        }
        demand(!f.fault,4,in);
        bool due=queued;
        queued=sent;
        sent=(next||flush)&&budget>D&&budget<=D+N;
        demand(f.send==due,5,out);
        demand(f.send_first==(due&&out==0)&&f.send_eol==(due&&out%W==W-1),6,out);
        if(due){
            demand(out<N,7,out);
            Pixel word=samples[out];
            demand(((f.payload^word)&(low^flag))==0,8,out);
            demand(((f.payload>>48)&1)==(word>>56),9,out);
            ++out;
        }
    }
    void good(bool bubbles){
        mark(1);
        while(in<N){
            if(bubbles){
                if((rng()&255)==0)for(int j=int(seed%67);j>0;j--)cycle(false);
                if(in%W==0)for(int j=0;j<11;j++)cycle(false);
            }
            cycle(true);
        }
        for(int i=0;i<D+8;i++)cycle(false);
        demand(out==N,10,out);
        mark(2);
    }
    void destructive(){
        for(int test=0;test<5;test++){
            mark(1);
            int count=test==4?N:(D+W*test);
            for(int i=0;i<count;i++)cycle(true);
            cycle(false,test==4?4:-1);
            if(test<4)cycle(true,test);
            mark(3);
        }
        const int stops[]={1,D-2,D,D+1,2*D+7,N-1,N,N+D-1};
        for(int s:stops){
            mark(1);
            for(int j=0;j<s;j++)cycle(j<N);
            mark((s%2)?3:0);
            for(int j=0;j<12;j++)cycle(false);
        }
    }
};
int main(){
    _setmode(_fileno(stdin),_O_BINARY);
    Run r;
    r.mark(0);
    for(;;){
        auto n=std::fread(samples.data(),sizeof(Pixel),N,stdin);
        if(!n)break;
        demand(n==N,11,int(n));
        if(!vectors)r.destructive();
        r.good(vectors%3==0);
        ++vectors;
    }
    demand(vectors>0&&std::feof(stdin),12,0);
    std::printf("PASS %d %llu %llu\n",vectors,static_cast<unsigned long long>(vectors)*N,
                static_cast<unsigned long long>(ticks));
}
