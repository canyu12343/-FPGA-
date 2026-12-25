// Dual-clock committed-line fixture. Output GMII octets to stdout only.
// This test binary never opens a socket, a programmer, or a camera.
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
        need(argc==3,"phase frame-id");
        unsigned phase=unsigned(std::atoi(argv[1]));
        unsigned id=unsigned(std::atoi(argv[2]));
        need(phase<27 && id>0,"invalid parameters");
        constexpr unsigned W=640,H=480,N=W*H,line=1829,frame=899517;
        _setmode(_fileno(stdin),_O_BINARY);_setmode(_fileno(stdout),_O_BINARY);
        std::vector<u8> raw(2*N);
        need(fread(raw.data(),1,raw.size(),stdin)==raw.size() && std::fgetc(stdin)==EOF,"raw stereo");
        VerilatedContext context;context.threads(1);
        auto ptr=std::make_unique<Vtb_metric_wire_v10>(&context);
        auto& d=*ptr;
        d.rst=1;d.tx=0;d.clk=0;d.stim_id=id;d.t_now=0;d.submit=0;
        d.available=0;d.stim_a=0;d.stim_b=0;d.row=0;d.eval();
        Time sys=0,mac=phase,sys_ticks=0,mac_ticks=0,previous=0;
        unsigned start=0,n=0,column=0,submitted=0,seen=0,peak=0;
        unsigned octets=0,packets=0,bytes=0,active=0,done=0;
        while(sys_ticks<1100000){
            ticks=std::min(sys,mac);
            bool a=sys==ticks,b=mac==ticks;
            if(a){
                d.rst=sys_ticks<40;d.t_now=sys_ticks;
                need(!d.boot_error,"grid boot failure");
                if(!start && d.boot_ready && sys_ticks>200)start=unsigned(sys_ticks)+8;
                d.submit=start && sys_ticks==start;
                unsigned elapsed=(start && sys_ticks>start)?unsigned(sys_ticks-start):0;
                // A paired row exists only *after* the sensor line is complete.
                d.available=start && ((n<N && elapsed>=(n/W+1)*line) ||
                            (n==N && elapsed>=frame && column==0));
                d.row=n/W;
                d.stim_a=n<N ? raw[2*n]:0;
                d.stim_b=n<N ? raw[2*n+1]:0;
                if(n==N && d.available)column=1;
                if(sys_ticks>100000)need(start!=0,"boot timeout");
            }
            d.eval();
            if(a && !d.rst){
                need(!d.err,"pipeline rejected");
                if(d.begin_pair)submitted++;
                if(d.strobe){
                    need(n<N && d.available,"read outside line");
                    n++;
                }
                if(d.pub){
                    need(seen<N && d.raw_check==unsigned(raw[2*seen]+(unsigned(raw[2*seen+1])<<8)),
                        "raw/Q6 alignment");
                    seen++;
                }
                if(d.retire){
                    need(n==N && seen==N && submitted==1 && !done,"bad commit");
                    done=unsigned(sys_ticks-start);
                }
            }
            d.clk=a;d.tx=b;d.eval();
            if(!d.rst){
                peak=std::max(peak,unsigned(d.used));
                need(peak<=32,"ring sequence");
                if(b){
                    if(d.enabled){
                        if(!active){
                            need(!packets || mac_ticks-previous>=1506,"short IFG");
                            previous=mac_ticks;octets=0;active=1;
                        }
                        need(std::putchar(d.byte_out)!=EOF,"output data");
                        octets++;bytes++;
                    }else if(active){
                        need(octets==1494,"bad Ethernet frame");
                        packets++;active=0;
                    }
                }
            }
            d.clk=0;d.tx=0;d.eval();
            if(a){sys+=125;sys_ticks++;}
            if(b){mac+=27;mac_ticks++;}
            if(packets==1600 && done)break;
        }
        std::fprintf(stderr,"EVENTS %u %u %u %u %u %u %u %u %u %u %u\n",submitted,n,seen,
              done,packets,bytes,peak,unsigned(d.high_raw),unsigned(d.led),unsigned(d.ccl_hash),unsigned(d.n_cc));
        need(packets==1600 && !d.err && bytes==1600u*1494 && done && d.accepted==1,"tail");
        need(std::fflush(stdout)==0,"output flush");
        d.final();
        return 0;
    }catch(const std::exception& e){
        std::fprintf(stderr,"FAIL %llu %s\n",(unsigned long long)ticks,e.what());return 1;
    }
}
