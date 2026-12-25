// Independent pixel schedule. Checks ring wrap, warm-up after kills and idle.
#include "Vtb_zncc_bank_v10.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>

static uint32_t rng=0x7c62351d;
static uint64_t half_ticks=0;
double sc_time_stamp(){return static_cast<double>(half_ticks);}
static uint32_t rnd(){
    rng^=rng<<13; rng^=rng>>17; rng^=rng<<5;
    return rng;
}
static constexpr int W=1280,H=25;
static unsigned lum(int k,int x,int y){
    unsigned v=unsigned(x)*93751+unsigned(y)*18112337+unsigned(k)*521;
    v=(v^(v>>15))*0x3141593u;
    return (v^(v>>17))&255;
}
int main(int argc,char** argv){
    Verilated::commandArgs(argc,argv);
    auto dut=std::make_unique<Vtb_zncc_bank_v10>();
    auto &v=*dut;
    uint64_t cycles=0,compared=0,total=0,reject=0,refined=0,valid_cols=0;
    int frame=0,count=0;
    const auto tick=[&](bool en,int index,bool flush,bool rst_n){
        int x=index%W,y=index/W,mode=frame%7;
        unsigned d=(mode==0?1:mode==1?95:mode==2?16:mode==3?60:mode==4?31:7);
        v.rst_n=rst_n; v.flush=flush; v.step=en;
        v.sof=en && index==0; v.eol=en && x==W-1;
        v.pix_l=lum(frame,x,y); v.pix_r=lum(frame,x+d,y);
        v.ok_l=mode!=4 || rnd()%241; v.ok_r=mode!=4 || rnd()%173;
        v.q6=mode==5?uint16_t(index+32000*(frame/7)):(mode==6?rnd()&8191:d*64+(rnd()%63)-31);
        if(!en || (mode==3 && (x%19==0))) v.q6=65535;
        v.conf=rnd();
        v.clk=0;v.eval();++half_ticks;v.clk=1;v.eval();++half_ticks;
        ++cycles;
        if(v.wrong || v.original!=v.sharded){
            std::fprintf(stderr,"DIVERGENCE frame=%d edge=%llu bank=0x%04x out=%llx/%llx\n",
                frame,(unsigned long long)cycles, v.wrong,(unsigned long long)v.original,(unsigned long long)v.sharded);
            std::exit(2);
        }
        valid_cols+=v.rr_valid;
        if(!v.rst_n || v.flush){
            if(v.original>>47 || v.rr_valid)std::exit(3);
            count=0;
        }
        if((v.original>>47)&1u){
            const auto r=v.original;
            if(((r>>46)&1)!=(count==0) || ((r>>45)&1)!=(count%W==W-1)){
                std::fprintf(stderr,"bad delimiters frame=%d count=%d word=%llx\n",frame,count,(unsigned long long)r);
                std::exit(4);
            }
            if(((r>>37)&255)!=lum(frame,count%W,count/W) || ((r>>29)&255)!=lum(frame,count%W+d,count/W)){
                std::fprintf(stderr,"bad luma frame=%d count=%d word=%llx\n",frame,count,(unsigned long long)r);
                std::exit(5);
            }
            ++count; ++total;
            refined+=(r>>4)&1u;
            reject+=r&1u;
        }
    };
    for(int j=0;j<4;++j)tick(false,0,false,false);
    for(frame=0;frame<21;++frame){
        count=0;
        if(frame==1 || frame==8 || frame==10 || frame==15){
            int cut=frame==1?71:frame==8?7999:frame==10?W*H:19835;
            for(int j=0;j<cut;++j)tick(true,j,false,true);
            tick(frame!=8,0,frame!=15,frame!=15);
            tick(false,0,false,true);
        }
        count=0;
        for(int j=0;j<W*H;++j){
            if(frame%3==1 && !(rnd()%8))for(int b=0,n=1+(rnd()%6);b<n;b++)tick(false,j,false,true);
            if(frame%3==2)tick(false,j,false,true);
            tick(true,j,false,true);
        }
        for(int j=0;j<5*W+96;++j)tick(false,0,false,true);
        if(count!=W*H){
            std::fprintf(stderr,"incomplete frame=%d count=%d\n",frame,count);
            return 6;
        }
        compared+=count;
    }
    v.final();
    if(!reject || refined<200000 || valid_cols<compared || total<compared || compared!=21*W*H)return 7;
    std::printf("PASS all cycles=%llu frames=%d complete_pixels=%llu valid_pixels=%llu R1_tokens=%llu refined=%llu rect_invalid=%llu\n",
        (unsigned long long)cycles,frame,(unsigned long long)compared,(unsigned long long)total,
        (unsigned long long)valid_cols,(unsigned long long)refined,(unsigned long long)reject);
}
