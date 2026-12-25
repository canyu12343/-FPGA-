// Compare each pre-MS7210 output sample, using no DUT memory or debug signals.
#include <verilated.h>
#include "Vcontest_view_v10.h"
#include <array>
#include <vector>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

static double simulation_tick=0.;
double sc_time_stamp(){return simulation_tick;}

using uint=unsigned int;
constexpr int VGA=640*480,WIDTH=1650,HEIGHT=750,PERIOD=WIDTH*HEIGHT;
using Frame=std::vector<uint8_t>;
struct Check {
    Vcontest_view_v10 dut;
    std::array<Frame,4> frames;
    uint64_t t=0,seen=0,visible=0,side=0,shade=0,pattern=0,button_pixels=0;
    uint64_t nextPixel;
    bool stopped=false;
    unsigned pos=0,scans=0,refresh=0,consumed=0;
    bool primed=false;
    int current=-1,pending=-1,age=15;
    uint last=0;
    bool button=false,prevBars=false,priorBars=false,activeBars=false;

    void expect(bool ok,const char* why){
        if(ok)return;
        std::cerr<<why<<" t="<<t<<" scan="<<scans<<" pos="<<pos
            <<" live="<<uint(dut.live)<<" current="<<current<<" pending="<<pending
            <<" pub="<<dut.published<<" skipped="<<dut.skipped<<"\n";
        throw std::runtime_error(why);
    }

    Check(const char *one,const char *two,int phase) : nextPixel(phase) {
        for(int k=0;k<4;k++){
            auto& v=frames[k]; v.resize(VGA*7);
            if(k<2){
                std::ifstream stream(k?two:one,std::ios::binary);
                expect(bool(stream.read(reinterpret_cast<char*>(v.data()),v.size()))&&stream.peek()<0,"wire length");
            }else{
                // The decimated half contains every Q6 bit pattern including
                // zero, 6144, and 65535. Adjacent filtered sites are unrelated.
                for(uint p=0;p<VGA;p++){
                    uint i=(p/1280)*320+(p%640)/2;
                    uint q=(i+2039*(k-2))&65535;
                    if(p%2||(p/640)%2)q^=0x3fff;
                    v[p*7+2]=uint8_t((i*103+47*k+p*33)&255);
                    v[p*7+4]=q&255;v[p*7+5]=q>>8;
                }
            }
        }
        expect(frames[0]!=frames[1],"need two distinct scenes");
        dut.rst=dut.prst=1;
        dut.launch=dut.valid=dut.commit=dut.abort_frame=dut.bars=0;
        dut.luma=dut.disparity=0;
        for(int k=0;k<15;k++)cycle();
        dut.rst=dut.prst=0;
    }

    uint colour(unsigned q){
        if(!q||q>=6144)return 0;
        uint rank=q<1024?q/64:q<3072?12+q/256:18+q/512;
        uint val=rank*8+4;
        uint ramp=(val%64)*4+(val%64)/16;
        switch(val/64){
        case 0:return ramp*256+255;
        case 1:return 65535-ramp;
        case 2:return (ramp<<16)+0xff00;
        default:return 0xffff00-ramp*256;
        }
    }

    uint raster(int x,int y){
        if(x>=1280||y>=720)return 0;
        visible++;
        if(activeBars||age>12){
            pattern++;
            if(activeBars&&age<=12)button_pixels++;
            const uint bars[]={0xffffff,0xffff00,0x00ffff,0x00ff00,0xff00ff,0xff0000,0x0000ff,0};
            return bars[x/160];
        }
        if(y<120||y>=600)return 0;
        expect(current>=0,"no image selected");
        const auto& v=frames[current];
        const uint k=7*(((y-120)&~1)*640+((x%640)&~1));
        if(x<640){
            shade++;
            uint y4=(15*v[k+2]+128)/256;
            return (y4*17)*0x010101;
        }
        side++;
        return colour(v[k+4]+v[k+5]*256);
    }

    void pixel(){
        // Control inputs are latched for display through the three-flop
        // button pipeline. Expected DE/HS/VS trail the raster counter by one.
        if(primed){
            int x=last%WIDTH,y=last/WIDTH;
            expect(dut.de==(x<1280&&y<720),"DE");
            expect(dut.hs==(x>=1390&&x<1430),"HS");
            expect(dut.vs==(y>=725&&y<730),"VS");
            uint want=raster(x,y);
            if(want!=dut.rgb){
                std::cerr<<"RGB at "<<x<<","<<y<<" got="<<dut.rgb<<" expected="<<want<<"\n";
                expect(false,"raster colour or bank");
            }
            seen++;
        }
        last=pos;
        primed=true;
        activeBars=priorBars;priorBars=prevBars;prevBars=button;button=dut.bars;
        if(++pos==PERIOD){
            pos=0;scans++;
            if(pending>=0){
                current=pending;pending=-1;age=0;refresh++;
                consumed|=1<<current;
            }else if(age<=12)age++;
        }
        expect(bool(dut.live)==(age<=12),"live age or publication at non-boundary");
    }

    // 297 MHz common timebase. Pixel edges every 4 ticks, system every
    // 11 ticks. The pixel domain can also remain completely stopped.
    void edge(bool clk,bool pix){
        simulation_tick=clk?t:nextPixel;
        dut.clk=dut.pix=0;dut.eval();
        dut.clk=clk;dut.pix=pix;dut.eval();
        if(pix&&!dut.prst)pixel();
    }
    void cycle(){
        while(nextPixel<t){
            if(!stopped)edge(false,true);
            nextPixel+=4;
        }
        bool simultaneous=nextPixel==t;
        edge(true,simultaneous&&!stopped);
        if(simultaneous)nextPixel+=4;
        t+=11;
    }
    void idle(uint n){for(uint i=0;i<n;i++)cycle();}
    void scan(){
        expect(!stopped,"dead clock");
        uint target=scans+1;
        while(scans<target)cycle();
        idle(20);
    }

    enum Action {Full,Partial,Abort,Skip};
    void send(int id,Action mode){
        int pub=dut.published,skip=dut.skipped;
        dut.launch=1;cycle();dut.launch=0;
        const auto& v=frames[id];
        int count=mode==Partial?VGA-1:mode==Abort?VGA/2:VGA;
        for(int k=0;k<count;k++){
            if((k+13*id)%37==0){dut.valid=0;cycle();}
            dut.valid=1;dut.luma=v[7*k+2];dut.disparity=v[7*k+4]+256*v[7*k+5];cycle();
        }
        dut.valid=0;
        idle(8);
        expect(pos>32&&PERIOD-pos>32,"ambiguous scheduling edge");
        dut.commit=mode!=Abort;
        dut.abort_frame=mode==Abort;
        cycle();
        dut.commit=dut.abort_frame=0;
        expect(dut.published==uint(pub+(mode==Full)),"publication");
        expect(dut.skipped==uint(skip+(mode==Partial||mode==Skip)),"drop count");
        if(mode==Full){
            expect(pending<0,"mailbox lost");pending=id;
        }
        idle(11);
    }

    void run(){
        idle(80);send(0,Full);scan();scan();
        // Toggle inside horizontal blanking in the same live line of
        // consecutive scans. Both panes must lose equal numbers of pixels.
        idle(108491);dut.bars=1;scan();idle(108491);dut.bars=0;scan();
        send(1,Abort);send(1,Partial);scan();
        stopped=true;send(2,Full);send(3,Skip);send(1,Skip);stopped=false;
        scan();scan();
        send(1,Full);scan();scan();
        send(3,Full);scan();scan();
        for(int i=0;i<4;i++){send(i,Full);scan();}
        scan(); // last full image, 12 more unchanged vertical periods then bars
        for(int i=0;i<13;i++)scan();
        expect(!dut.live,"stale frame remained visible");
        scan();send(0,Full);scan();scan();
        expect(dut.live&&consumed==15&&dut.published==refresh,"resume or bank coverage");
        expect(button_pixels==1280*720,"override length");
        expect(side==shade&&side>=8*640*480&&pattern>=2*1280*720,"coverage");
        std::cout<<"PASS samples="<<seen<<" scans="<<scans<<" active="<<visible
            <<" luma="<<shade<<" colour="<<side<<" pattern="<<pattern
            <<" button="<<button_pixels<<" published="<<dut.published<<" skipped="<<dut.skipped<<"\n";
        dut.final();
    }
};

int main(int argc,char **argv){
    if(argc!=4)return 2;
    Verilated::commandArgs(argc,argv);
    try{Check c(argv[1],argv[2],std::stoi(argv[3]));c.run();return 0;}
    catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
