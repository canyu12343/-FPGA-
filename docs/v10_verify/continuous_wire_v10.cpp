// Continuous, synthetic post-line-pair test. One reset and grid boot.
// A terminal from the previous exposure coincides with the next SOF.
// The row queue IDs, request IDs and wall time are separate input pins.
#include "Vtb_metric_wire_v10.h"
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <memory>
#include <algorithm>
#include <vector>
#include <stdexcept>
#include <fcntl.h>
#include <io.h>
using u8=std::uint8_t;
using Time=std::uint64_t;
static Time ticks;
double sc_time_stamp(){return double(ticks);}
static void need(bool x,const char* s){if(!x)throw std::runtime_error(s);}
int main(int argc,char** argv){
    try{
        need(argc==6,"phase first-id frames line-cycles period");
        unsigned phase=unsigned(std::strtoul(argv[1],nullptr,10));
        unsigned id=unsigned(std::strtoul(argv[2],nullptr,10));
        unsigned frames=unsigned(std::atoi(argv[3])),line=unsigned(std::atoi(argv[4])),period=unsigned(std::atoi(argv[5]));
        need(phase<27 && frames>=3 && frames<=10 && line>=1800 && line<=1829 &&
            period>=line*490 && period<=900000,"invalid parameters");
        constexpr unsigned W=640,H=480,N=W*H;
        _setmode(_fileno(stdin),_O_BINARY);_setmode(_fileno(stdout),_O_BINARY);
        std::vector<u8> raw(2*N*frames);
        need(fread(raw.data(),1,raw.size(),stdin)==raw.size() && std::fgetc(stdin)==EOF,"raw stereo");
        VerilatedContext context;context.threads(1);
        auto ptr=std::make_unique<Vtb_metric_wire_v10>(&context);
        auto& d=*ptr;
        d.rst=1;d.tx=0;d.clk=0;d.stim_id=id;d.queued_id=id;d.t_now=0;
        d.submit=0;d.available=0;d.stim_a=0;d.stim_b=0;d.row=0;d.sy_line=line;d.eval();
        Time sys=0,mac=phase,sys_ticks=0,mac_ticks=0,previous=0;
        unsigned start=0,n=0,offered=0,submitted=0,seen=0,peak=0,head=0,delayed=0;
        unsigned octets=0,packets=0,bytes=0,active=0,done=0,terminal=0,max_slip=0,water=0;
        unsigned frame_start=0,launch_slip=0;
        while(sys_ticks<Time(frames)*period+210000){
            ticks=std::min(sys,mac);
            const bool a=sys==ticks,b=mac==ticks;
            if(a){
                d.rst=sys_ticks<40;
                // Cross the 64-bit timestamp wrap in the third frame.
                d.t_now=Time(sys_ticks)-Time(2*period+80000);
                need(!d.boot_error,"grid boot failure");
                if(!start && d.boot_ready && sys_ticks>200)start=unsigned(sys_ticks)+8;
                if(sys_ticks>100000)need(start!=0,"boot timeout");
                d.submit=start && offered<frames && sys_ticks==start+Time(offered)*period;
                d.stim_id=id+offered;
                d.queued_id=id+head;
                d.available=0;d.row=n/W;d.stim_a=0;d.stim_b=0;
                if(start && head<frames && sys_ticks>=start+Time(head)*period){
                    const unsigned elapsed=unsigned(sys_ticks-start-Time(head)*period);
                    // Four committed rows may be delayed together, within
                    // the 16-slot sensor budget, every other exposure.
                    const unsigned skew=(head%2 && n/W>=220 && n/W<224)?4:0;
                    const unsigned release=(n/W+1+skew)*line+(n/W%2);
                    d.available=n<N ? elapsed>=release:elapsed>=period;
                    if(n<N){
                        unsigned k=2*(head*N+n);
                        d.stim_a=raw[k];d.stim_b=raw[k+1];
                        unsigned ready=std::min(480u,elapsed/line);
                        need(ready>=n/W && ready-n/W<=16,"sensor line FIFO budget");
                        water=std::max(water,ready-n/W);
                    }
                }
            }
            d.eval();
            bool commit=a && !d.rst && d.retire;
            unsigned loc_hash=d.ccl_hash,regions=d.n_cc;
            if(a && !d.rst){
                need(!d.err,"pipeline rejected");
                if(d.submit)offered++;
                if(d.held_now)delayed++;
                if(d.begin_pair){
                    need(submitted==done && submitted<offered && submitted<frames,"admission");
                    frame_start=start+submitted*period;
                    launch_slip=unsigned(sys_ticks)-frame_start;
                    need(launch_slip<=18500,"late offer");
                    max_slip=std::max(max_slip,launch_slip);
                    submitted++;
                }
                if(d.strobe){
                    need(head<submitted && n<N && d.available,"read outside offered row");
                    n++;
                    need(bool(d.paired_pop)==(n%W==0),"pop out of phase");
                }else if(d.paired_pop){
                    need(d.available && n==N && terminal==head && head<frames,"terminal was not ordered");
                    terminal++;head++;n=0;
                }
                if(d.pub){
                    need(seen<submitted*N && d.raw_check==unsigned(raw[2*seen]+(unsigned(raw[2*seen+1])<<8)),
                        "raw/Q6 alignment across frames");
                    seen++;
                }
                if(commit){
                    need(terminal==done+1 && seen==(done+1)*N && submitted==done+1,"bad commit");
                    done++;
                }
            }
            d.clk=a;d.tx=b;d.eval();
            if(!d.rst){
                peak=std::max(peak,unsigned(d.used));
                need(peak<=32,"ring sequence");
                if(commit){
                    std::fprintf(stderr,"FRAME %u %u %u %u %u %u %u %u %u %llu\n",id+done-1,
                        launch_slip,unsigned(sys_ticks)-frame_start,peak,unsigned(d.high_raw),
                        unsigned(d.led),loc_hash,regions,water,
                        (unsigned long long)(Time(frame_start)-Time(2*period+80000)));
                }
                if(b){
                    if(d.enabled){
                        if(!active){
                            need(!packets || mac_ticks-previous>=1506,"short IFG");
                            previous=mac_ticks;octets=0;active=1;
                        }
                        need(std::putchar(d.byte_out)!=EOF,"output data");
                        octets++;bytes++;
                    }else if(active){
                        need(octets==1494,"bad frame length");
                        packets++;active=0;
                    }
                }
            }
            d.clk=0;d.tx=0;d.eval();
            if(a){sys+=125;sys_ticks++;}
            if(b){mac+=27;mac_ticks++;}
            if(packets==frames*1600 && done==frames)break;
        }
        need(!d.err && packets==frames*1600 && bytes==packets*1494 && done==frames &&
             seen==frames*N && d.accepted==frames && terminal==frames && delayed>0,"tail");
        std::fprintf(stderr,"TOTAL %u %u %u %u %u %u %u\n",done,packets,bytes,peak,max_slip,delayed,water);
        need(std::fflush(stdout)==0,"output flush");
        d.final();return 0;
    }catch(const std::exception& e){
        std::fprintf(stderr,"FAIL %llu %s\n",(unsigned long long)ticks,e.what());return 1;
    }
}
