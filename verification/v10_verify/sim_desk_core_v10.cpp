// Local only. Read one authorized raster at a time from a pipe. Never emit
// any initialized or replayed pixel, mask, coordinate, image or waveform.
#include "Vtb_desk_core_v10.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <memory>
#include <fcntl.h>
#include <io.h>
#include <stdexcept>
using chip = Vtb_desk_core_v10;
using u8 = std::uint8_t;
constexpr int W=640, H=480, N=W*H;
static double sim_ticks=0;
double sc_time_stamp(){return sim_ticks;}
static void need(bool a,const char* why) {
    if(!a) throw std::runtime_error(why);
}
static void next(chip& d){
    sim_ticks+=1;d.clk=1;d.eval();
    sim_ticks+=1;d.clk=0;d.eval();
}
int main(int argc,char** argv){
    try {
        need(argc==2,"cadence required");
        const int spacing=std::atoi(argv[1]);
        need(spacing==0 || spacing==1829,"invalid cadence");
        _setmode(_fileno(stdin),_O_BINARY);
        VerilatedContext context;
        context.threads(1);
        auto ptr=std::make_unique<chip>(&context);
        auto& d=*ptr;
        auto buffer=std::make_unique<std::array<u8,7*N>>();
        d.rst=1;d.clk=0;d.fire=0;d.sof=0;d.eol=0;d.raw_l=0;d.raw_r=0;
        d.current_id=1;d.tick=0;d.eval();
        for(int j=0;j<12;j++)next(d);
        d.rst=0;
        for(int i=0;!d.booted && i<100000;i++)next(d);
        need(d.booted && !d.boot_failure,"grid boot failed");
        for(int f=0;f<8;f++){
            need(std::fread(buffer->data(),1,7*N,stdin)==7*N,"short input");
            for(int i=0;i<12;i++)next(d);
            d.current_id=f+1;d.tick=900000ull*(f+1);
            need(d.frame_ready && d.done==unsigned(f),"frame blocked");
            int sent=0,seen=0,loc=0,loc_flags=-1,fg=-1,stalls=0,t=0,has_issue=0;
            std::array<int,4> err={0,0,0,0};
            while(d.done==unsigned(f) && t<1500000){
                bool due=sent<N && t>=spacing*(sent/W);
                // line_pair_v9 presents SOF before the first ready decision.
                d.fire=0;d.sof=due && sent==0;d.eol=due && sent%W==W-1;
                if(due){
                    d.raw_l=(*buffer)[sent*7];
                    d.raw_r=(*buffer)[sent*7+1];
                }
                d.eval();
                d.fire=due && d.ready;
                if(due && !d.fire)stalls++;
                if(d.fire)sent++;
                d.eval();
                need(!d.drops && !d.boot_failure && !d.join_errors,"frame contract fault");
                if(d.v){
                    need(seen<N && d.ofid==unsigned(f+1) && d.epoch==1 &&
                         d.ocal==0x09000001 && d.first==(seen==0) &&
                         d.last==(seen%W==W-1),"wrong output coordinate or identity");
                    auto const* p=buffer->data()+7*seen;
                    err[0]+=d.l!=p[2];err[1]+=d.r!=p[3];
                    err[2]+=d.q!=(unsigned(p[4])|(unsigned(p[5])<<8));
                    err[3]+=d.confidence!=p[6];
                    seen++;
                }
                if(d.loc_v){
                    loc++;loc_flags=d.loc_detail>>20;fg=d.loc_detail&0xfffff;
                    has_issue=d.loc_bad;
                    need(bool(loc_flags)==bool(has_issue) && d.loc_result==!has_issue,"CCL state");
                }
                next(d);t++;
            }
            if(sent!=N || seen!=N || loc!=1 || d.admitted!=unsigned(f+1) ||
               d.done!=unsigned(f+1) || d.drops)
                std::fprintf(stderr,"STATE %d %d %d %d %d %d\n",sent,seen,loc,d.admitted,d.done,d.drops);
            need(sent==N && seen==N && loc==1 && d.admitted==unsigned(f+1) &&
                 d.done==unsigned(f+1) && !d.drops,"unfinished frame");
            std::printf("FRAME %d %d %d %d %d %d %d %d %d %d\n",f,seen,t,stalls,
                        fg,loc_flags,err[0],err[1],err[2],err[3]);
            std::fflush(stdout);
        }
        need(std::fgetc(stdin)==EOF,"unexpected extra bytes");
        d.final();
        std::puts("DRAINED");
        return 0;
    } catch(const std::exception& e) {
        std::fprintf(stderr,"REPLAY ERROR %s\n",e.what());
        return 1;
    }
}
