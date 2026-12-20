// End-to-end production RTL. Neither ready nor lock is overridden.
#include <verilated.h>
#include "Vtb_sync_system_v9.h"
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <fstream>
#include <vector>
#include <stdexcept>

static uint8_t gray(int x,int y) {
    int v=((x*71+y*23+x*y*17)^((x*x*19+y*y*7)>>2))&255;
    int a=(v&248)|(v>>5), b=(v&252)|(v>>6);
    return (a+b)/2;
}
static void need(bool b,const char *s) { if(!b)throw std::runtime_error(s); }

struct Capture {
    std::ofstream stream;
    int phase=-1, delay=0, bytes=0, value=0;
    Capture(): stream("sync.bin",std::ios::binary) {need(stream.good(),"file");}
    void sample(int pin) {
        if(phase<0) {
            if(!pin){phase=0;delay=14;value=0;}
            return;
        }
        if(--delay>0)return;
        if(phase==0)need(!pin,"start bit");
        else if(phase<=8)value|=pin<<(phase-1);
        else need(pin,"stop bit");
        delay=29;
        if(++phase==11){stream.put(static_cast<char>(value));bytes++;phase=-1;}
    }
};
int main(int argc,char **argv) {
    Verilated::commandArgs(argc,argv);
    const int bad=argc==2?std::atoi(argv[1]):-1;
    if(bad!=0 && bad!=1)return 2;
    const int target=bad?2:15;
    Vtb_sync_system_v9 top;
    top.clk=0;top.lp=0;top.rp=0;top.reset=1;top.short_first=bad;top.eval();
    // Half periods 8 and 9 in common ticks give 27:24 MHz. Offset both eyes.
    uint64_t c=8,l=3,r=6;
    int ticks=0,pixels=0,replays=0,tail=0,near=0,area=0,skew=0;
    bool everFault=false,everLock=false,everFrozen=false,init=false;
    std::vector<uint16_t> first;
    Capture serial;
    try {
        while(ticks<50000000 && !Verilated::gotFinish()) {
            uint64_t now=std::min(c,std::min(l,r));
            bool clock=(now==c);
            if(clock){top.clk=!top.clk;c+=8;}
            if(now==l){top.lp=!top.lp;l+=9;}
            if(now==r){top.rp=!top.rp;r+=9;}
            if(clock && !top.clk && ticks>=64)top.reset=0;
            top.eval();
            if(!clock || !top.clk)continue;
            ++ticks;
            if(top.reset || ticks<80)continue;
            serial.sample(top.uart);
            need(!top.failed && !top.overflow,"camera, join or UART fault");
            if(!init && top.sensor_ok) {
                init=true;
                std::cout<<"INIT ticks="<<ticks<<" id="<<top.pair_id<<std::endl;
            }
            if(top.locked) {
                need(top.ae && top.sensor_ok,"false lock");
                if(!everLock) {
                    everLock=true;skew=int32_t(top.delta);
                    std::cout<<"LOCK ticks="<<ticks<<" id="<<top.pair_id
                             <<" ticks_skew="<<skew<<" steps="<<top.nudges<<std::endl;
                    need(std::abs(skew+105)<=5 && top.nudges==1,"servo residual");
                }
            } else need(!everLock,"unexpected unlock");
            if(top.invalid) {
                need(bad && !top.frozen && !top.joined && !top.completed,"bad frame leaked");
                if(!everFault)std::cout<<"REJECT ticks="<<ticks<<" id="<<top.pair_id<<std::endl;
                everFault=true;
            }
            if(top.frozen && !everFrozen) {
                need(everLock && everFault==bool(bad),"premature commit");
                everFrozen=true;
                std::cout<<"FROZEN ticks="<<ticks<<" id="<<top.pair_id<<std::endl;
            }
            if(top.joined) {
                need(top.frozen && everFrozen && !top.invalid,"uncommitted replay");
                int x=pixels%160,y=pixels/160;
                need(pixels<19200 && bool(top.sof)==(pixels==0) && bool(top.eol)==(x==159),"raster");
                need(top.left_y==gray(x,y) && top.right_y==gray(x+7,y),"luma changed");
                if(!replays) {
                    first.push_back(top.disp);
                    if(x>=45 && x<148 && y>=12 && y<108) {
                        area++;near+=std::abs(int(top.disp)-7*64)<=64;
                    }
                } else need(top.disp==first.at(pixels),"depth changed on repeat");
                pixels++;
            }
            if(top.done) {
                need(pixels==19200,"replay incomplete");
                pixels=0;replays++;
                std::cout<<"REPLAY n="<<replays<<" ticks="<<ticks<<" patch="<<near<<"/"<<area<<std::endl;
            }
            if(top.completed==target && ++tail==51000)break;
        }
        serial.stream.close();
        need(ticks<50000000 && !Verilated::gotFinish(),"watchdog");
        need(everLock && everFault==bool(bad) && everFrozen && init && replays==target && !pixels,"state");
        need(near*100>=95*area && area==9888,"coarse displacement");
        need(serial.bytes>58 && !serial.stream.fail(),"no wire data");
        std::ofstream depth("depth_q6.bin",std::ios::binary);
        for(auto v:first){depth.put(static_cast<char>(v&255));depth.put(static_cast<char>(v>>8));}
        depth.close();need(!depth.fail(),"depth file");
        std::cout<<"PASS sync short="<<bad<<" ticks="<<ticks<<" replays="<<replays<<" wire_bytes="<<serial.bytes
                 <<" pixels="<<19200*replays<<" skew="<<skew<<" patch="<<near<<"/"<<area<<std::endl;
        top.final();return 0;
    } catch(const std::exception& e) {
        std::cerr<<"FAIL "<<e.what()<<" ticks="<<ticks<<" pair="<<top.pair_id<<" pixels="<<pixels<<" steps="<<top.nudges
                 <<" dt="<<int32_t(top.delta)<<" replays="<<replays<<" ready="<<int(top.sensor_ok)<<" locked="<<int(top.locked)
                 <<" bad="<<int(top.invalid)<<" overflow="<<int(top.overflow)<<std::endl;
        top.final();return 1;
    }
}
