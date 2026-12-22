// Compare each pre-MS7210 output sample, using no DUT memory or debug signals.
#include <verilated.h>
#include "Vcontest_view_v11.h"
#include <array>
#include <algorithm>
#include <cstdlib>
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
    Vcontest_view_v11 dut;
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
                    if(k==3 && p%2)q=(q+63)&65535;
                    if(k==3 && (p/640)%2)q=(q+1)&65535;
                    v[p*7+6]=uint8_t(k==2?194:((p/1280)%4==0?2:66));
                    v[p*7+2]=uint8_t((i*103+47*k+p*33)&255);
                    v[p*7+4]=q&255;v[p*7+5]=q>>8;
                }
            }
        }
        expect(frames[0]!=frames[1],"need two distinct scenes");
        dut.rst=dut.prst=1;
        dut.launch=dut.valid=dut.commit=dut.abort_frame=dut.bars=0;
        dut.luma=dut.disparity=dut.confidence=0;
        certificate(2);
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

    struct Marks{int x0,y0,x1,y1,x,y,z;uint status;};
    static constexpr Marks tags[4]={
        {202,143,457,323,-1,1,465,55978}, // Range1, first camera exposure
        {211,139,452,329,4,2,462,55978},
        {0,0,0,0,0,0,0,0xcc00},
        {0,0,639,479,9742,-9999,8316,0xd924}
    };

    void certificate(int id){
        auto a=tags[id];
        dut.certificate[0]=uint(a.z);dut.certificate[1]=uint(a.y);dut.certificate[2]=uint(a.x);
        dut.certificate[3]=uint(a.x1*65536+a.y1);
        dut.certificate[4]=uint(a.x0*65536+a.y0);
        dut.certificate[5]=a.status;
    }

    uint zone(int index){
        const uint c[]={0x32c99e,0xffc459,0xff574c,0x8e9db3};
        return c[index];
    }

    static uint letter(char c,int row){
        switch(c){
            case '0':{ const uint rows[]={14,17,19,21,25,17,14}; return rows[row]; }
            case '1':{ const uint rows[]={4,12,4,4,4,4,14}; return rows[row]; }
            case '2':{ const uint rows[]={14,17,1,2,4,8,31}; return rows[row]; }
            case '3':{ const uint rows[]={30,1,1,14,1,1,30}; return rows[row]; }
            case '4':{ const uint rows[]={2,6,10,18,31,2,2}; return rows[row]; }
            case '5':{ const uint rows[]={31,16,16,30,1,1,30}; return rows[row]; }
            case '6':{ const uint rows[]={14,16,16,30,17,17,14}; return rows[row]; }
            case '7':{ const uint rows[]={31,1,2,4,4,8,8}; return rows[row]; }
            case '8':{ const uint rows[]={14,17,17,14,17,17,14}; return rows[row]; }
            case '9':{ const uint rows[]={14,17,17,15,1,1,14}; return rows[row]; }
            case 'A':{ const uint rows[]={14,17,17,31,17,17,17}; return rows[row]; }
            case 'C':{ const uint rows[]={14,17,16,16,16,17,14}; return rows[row]; }
            case 'D':{ const uint rows[]={30,17,17,17,17,17,30}; return rows[row]; }
            case 'E':{ const uint rows[]={31,16,16,30,16,16,31}; return rows[row]; }
            case 'G':{ const uint rows[]={14,17,16,23,17,17,15}; return rows[row]; }
            case 'I':{ const uint rows[]={14,4,4,4,4,4,14}; return rows[row]; }
            case 'L':{ const uint rows[]={16,16,16,16,16,16,31}; return rows[row]; }
            case 'M':{ const uint rows[]={17,27,21,21,17,17,17}; return rows[row]; }
            case 'N':{ const uint rows[]={17,25,25,21,19,19,17}; return rows[row]; }
            case 'O':{ const uint rows[]={14,17,17,17,17,17,14}; return rows[row]; }
            case 'P':{ const uint rows[]={30,17,17,30,16,16,16}; return rows[row]; }
            case 'Q':{ const uint rows[]={14,17,17,17,21,18,13}; return rows[row]; }
            case 'R':{ const uint rows[]={30,17,17,30,20,18,17}; return rows[row]; }
            case 'T':{ const uint rows[]={31,4,4,4,4,4,4}; return rows[row]; }
            case 'W':{ const uint rows[]={17,17,17,21,21,27,17}; return rows[row]; }
            case 'X':{ const uint rows[]={17,17,10,4,10,17,17}; return rows[row]; }
            case 'Y':{ const uint rows[]={17,17,10,4,4,4,4}; return rows[row]; }
            case 'Z':{ const uint rows[]={31,1,2,4,8,16,31}; return rows[row]; }
            case '+':{ const uint rows[]={0,4,4,31,4,4,0}; return rows[row]; }
            case '-':{ const uint rows[]={0,0,0,31,0,0,0}; return rows[row]; }
            default:return 0;
        }
    }

    static std::string mm(int n){
        std::string digits=std::to_string(std::abs(n));
        return (n<0?"-":"+")+std::string(4-digits.size(),'0')+digits;
    }

    uint badge(const Marks& tag,int x,int y){
        uint global=(tag.status>>10)&3;
        uint backdrop=0x0b1622;
        if((y>=32&&y<60)||(y>=640&&y<668)){
            bool head=y<120;
            std::string words=head?" PG200   RECT L       D96   Q6   ZNCC":
                (tag.status>>12)==13 ? " ROI  X"+mm(tag.x)+"  Y"+mm(tag.y)+
                      "  Z"+mm(tag.z)+"  MM   RAW" : " NO ROI                            RAW";
            uint ix=uint(x)/32;
            if(ix>=words.size()||x%32>=20)return backdrop;
            if(!(letter(words[ix],(y%32)/4)&(16>>(x%32/4))))return backdrop;
            if(!head&&ix>=35)return zone(global);
            if(ix<(head?6u:5u))return 0x42efce;
            return 0xe2effb;
        }
        if(y>=80&&y<92&&x>=720&&x<1200){
            const uint j=(x-720)/16;
            return colour(j<16?64*j+1:j<24?256*(j-12):512*(j-18));
        }
        if(y>=83&&y<89&&x>=32&&x<616)return 0x286860;
        if(y>=684&&y<700&&x%256>=8&&x%256<248)
            return zone(global==3?3:(tag.status>>(2*(x/256)))&3);
        return backdrop;
    }

    uint tile(const Frame& v,int x,int y){
        const uint i=((y-120)/2)*1280+((x%640)/2)*2;
        uint n=0,light=0;
        std::array<uint,4> q;
        for(auto index:{i,i+1,i+640,i+641}){
            const uint k=index*7;
            uint d=v[k+4]+256*v[k+5],conf=v[k+6];
            light+=v[k+2];
            if(d>=1&&d<6144&&(conf&2)&&!(conf&16)&&(conf&64))q[n++]=d;
        }
        if(x<640)return ((light*15+512)/1024)*0x111111;
        if(n<3)return 0;
        std::sort(q.begin(),q.begin()+n);
        for(uint k=0;k+2<n;k++){
            if(q[k+1]-q[k]<=64&&q[k+2]-q[k+1]<=64)return colour(q[1]);
        }
        return 0;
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
        expect(current>=0,"no image selected");
        const auto& a=tags[current];
        if(y<120||y>=600)return badge(a,x,y);
        if(x<640){
            shade++;
            int dx=std::min(x-a.x0,a.x1-x);
            int dy=std::min(y-120-a.y0,a.y1-y+120);
            if((a.status>>12)==13&&dx>=0&&dy>=0&&std::min(dx,dy)<2&&std::max(dx,dy)<16)
                return 0x42efce;
        }else side++;
        return tile(frames[current],x,y);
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
            dut.valid=1;dut.luma=v[7*k+2];dut.disparity=v[7*k+4]+256*v[7*k+5];
            dut.confidence=v[7*k+6];cycle();
        }
        dut.valid=0;
        idle(8);
        expect(pos>32&&PERIOD-pos>32,"ambiguous scheduling edge");
        certificate(id);
        dut.commit=mode!=Abort;
        dut.abort_frame=mode==Abort;
        cycle();
        dut.commit=dut.abort_frame=0;
        certificate((id+2)%4);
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
