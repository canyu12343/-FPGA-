// Synthetic camera pins, no sockets. Five exact rational clocks in one timebase.
// Inputs are neutral RGB565, MSB first. Check both the camera reader and
// the joined raw plane before doing independent OSC9 and video checks in Python.
#include <verilated.h>
#include "Vtb_dvp_v11.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <vector>
#include <fcntl.h>
#include <io.h>

using Time=std::uint64_t;
using u8=std::uint8_t;
constexpr unsigned W=640,H=480,N=W*H,LINE=3792,PERIOD=LINE*492;
constexpr Time SYS=77000,TX=16632,PIX=28000,DVP=37125; // 2079000/27,125,74.25,56
constexpr unsigned WARM=3;
constexpr Time START=SYS*70000;
static Time ticks;
double sc_time_stamp(){return double(ticks);}
static void need(bool condition,const char *s){if(!condition)throw std::runtime_error(s);}

static unsigned rgb(unsigned gray){
    return (gray>>3)*2048+(gray>>2)*32+(gray>>3);
}
static unsigned luma(unsigned gray){
    unsigned r=gray>>3,g=gray>>2;
    return ((r*8+r/4)+(g*4+g/16))/2;
}

struct Camera{
    unsigned frame=0,n=0;
    void drive(bool active,unsigned frames,const std::vector<u8>& data,int eye,
               unsigned broken,unsigned damage_row,u8& vs,u8& href,u8& bus){
        vs=href=bus=0;
        if(!active)return;
        unsigned row=n/LINE,column=n%LINE;
        vs=(row<2);
        bool capture=frame<WARM+frames;
        unsigned width=((frame+1==broken)&&eye==1&&row==damage_row+6)?1279:1280;
        if(capture&&row>=6&&row<H+6&&column>=784&&column<784+width){
            href=1;
            const unsigned k=(row-6)*W+(column-784)/2;
            const unsigned v=frame<WARM?105:data[2*((frame-WARM)*N+k)+eye];
            bus=u8(rgb(v)>>(column%2==0?8:0));
        }
        if(++n==PERIOD){frame++;n=0;}
    }
};

struct Screen{
    std::array<unsigned,256> table{};
    unsigned crc=~0u,n=0,scans=0,active=0,rows=0,width=0,fields=0;
    bool vs=false,prev_de=false;
    Screen(){
        for(unsigned j=0;j<256;j++){
            unsigned x=j;
            for(int k=0;k<8;k++)x=(x>>1)^((x&1)?0xedb88320u:0);
            table[j]=x;
        }
    }
    void add(u8 c){crc=table[(crc^c)&255]^(crc>>8);}
    void read(Vtb_dvp_v11& d){
        if(d.o_de_out){
            if(!prev_de){rows++;width=0;}
            width++;active++;
            if(d.o_live){add(d.o_r_out);add(d.o_g_out);add(d.o_b_out);n++;}
        }else if(prev_de)need(width==1280,"invalid DE line length");
        if(!vs&&d.o_vs_out){
            if(scans)need(rows==720&&active==1280*720,"display shape");
            if(n){
                need(n==1280*720,"incomplete live frame");
                std::fprintf(stderr,"SCREEN %u %u %u\n",scans,unsigned(~crc),unsigned(d.o_published));
                n=0;crc=~0u;fields++;
            }
            scans++;rows=active=0;
        }
        vs=d.o_vs_out;prev_de=d.o_de_out;
    }
};

int main(int argc,char** argv){
  try{
    need(argc==6,"skew, count, phase, short-line physical frame, image row");
    const int skew=std::atoi(argv[1]);
    const unsigned count=unsigned(std::atoi(argv[2])),phase=unsigned(std::atoi(argv[3]));
    const unsigned fault=unsigned(std::atoi(argv[4]));
    const unsigned damage_row=unsigned(std::atoi(argv[5]));
    need(damage_row<H && ((fault==0&&damage_row==0)||(fault>WARM&&damage_row>0)),"damage row");
    need(count>=2&&count<=12&&phase<15000&&std::abs(skew)<500&&fault<=WARM+count,"parameters");
    _setmode(_fileno(stdin),_O_BINARY);_setmode(_fileno(stdout),_O_BINARY);
    std::vector<u8> data(2*N*count);
    need(fread(data.data(),1,data.size(),stdin)==data.size()&&std::fgetc(stdin)==EOF,"RGB565 source");
    std::vector<unsigned> expected(count*N);
    for(unsigned i=0;i<count*N;i++)expected[i]=luma(data[2*i])+256*luma(data[2*i+1]);

    VerilatedContext context;context.threads(1);
    auto ptr=std::make_unique<Vtb_dvp_v11>(&context);
    auto& d=*ptr;
    Screen video;
    Camera left,right;
    d.clk=d.tx=d.pix=d.cam1_pclk=d.cam2_pclk=d.rstn=0;
    d.cam1_data=d.cam2_data=d.cam1_vsync=d.cam2_vsync=d.cam1_href=d.cam2_href=0;d.eval();
    // Distinct PCLK phases. Right VSYNC occurs skew system clocks later.
    const Time start1=START+Time(std::max(0,-skew))*SYS;
    const Time start2=START+Time(std::max(0,skew))*SYS;
    Time sys=0,mac=phase,video_t=phase/3+11,cam1=start1%DVP,cam2=(start2+phase+41)%DVP;
    if(cam2==cam1)cam2++;
    Time prev_mac=0,mac_clocks=0;
    unsigned packets=0,octets=0,bytes=0,peak=0,left_peak=0,right_peak=0,raw_peak=0;
    unsigned done=0,launched=0,seen=0,accepted=0,held=0,abort_count=0;
    unsigned current=0,after=0;
    bool active=false,inframe=false;
    const bool damage=fault>WARM;
    const unsigned target=count-unsigned(damage);
    Time limit=start2+(count+WARM)*Time(PERIOD)*DVP+SYS*1200000;
    while(ticks<limit){
        ticks=std::min({sys,mac,video_t,cam1,cam2});
        const bool cs=sys==ticks,ct=mac==ticks,cp=video_t==ticks,cl=cam1==ticks,cr=cam2==ticks;
        if(cs)d.rstn=ticks>=SYS*40;
        if(cl)left.drive(ticks>=start1,count,data,0,fault,damage_row,d.cam1_vsync,d.cam1_href,d.cam1_data);
        if(cr)right.drive(ticks>=start2,count,data,1,fault,damage_row,d.cam2_vsync,d.cam2_href,d.cam2_data);
        if(cl||cr||cs)d.eval();
        bool commit=false;
        unsigned id=0,hash=0,regions=0;
        if(cs&&d.rstn&&ticks>START){
            if(d.o_pair_ready)std::fprintf(stderr,"PAIR %u %u %u %lld %lld %d %u %u %u\n",d.o_pair_id,d.o_c1_fcnt,
                d.o_c2_fcnt,(long long)d.o_pair_tL,(long long)d.o_pair_tR,int(d.o_pair_dt_cyc),
                d.o_line_left,d.o_line_right,unsigned(d.o_vts_locked));
            // ABORT is a deliberate rejection of one open transport frame.
            // The counter is sticky. No unrelated fault is ever waived.
            if(d.err!=(abort_count?2:0)||d.queue_rejects!=abort_count||d.drop_count>abort_count){
                std::fprintf(stderr,"ERROR %u %u %u %u\n",unsigned(d.err),d.o_lost,unsigned(d.o_faults),unsigned(d.o_pair_id));
                throw std::runtime_error("transport or camera state");
            }
            if(d.ticket)held++;
            if(d.launch&&d.admitted_id<=WARM+count){
                need(!inframe&&d.admitted_id==WARM+launched+1,"admission order");
                current=launched++;inframe=true;accepted=seen=0;
            }
            if(d.abort_frame&&inframe){
                std::fprintf(stderr,"ABORT %u %u %u %u\n",current+1+WARM,accepted,seen,d.drop_count);
                need(current+1+WARM==fault && abort_count==0 && accepted==damage_row*W &&
                    seen<=accepted,"unexpected cancellation or accepted damaged line");
                inframe=false;abort_count++;
            }else if(inframe){
                if(d.fire){
                    need(accepted<N&&d.raw_in==expected[current*N+accepted],"DVP read order");accepted++;
                }
                if(d.depth){
                    need(seen<N&&d.raw_out==expected[current*N+seen],"SGM raw alignment");seen++;
                }
                if(d.o_committed){
                    need(accepted==N&&seen==N&&current+WARM+1==d.o_commit_id&&d.o_commit_id!=fault,"commit");
                    id=d.o_commit_id;hash=d.o_loc_hash;regions=d.o_component_count;
                    inframe=false;commit=true;done++;
                }
            }
        }
        d.clk=cs;d.tx=ct;d.pix=cp;d.cam1_pclk=cl;d.cam2_pclk=cr;d.eval();
        if(d.rstn){
            if(cp)video.read(d);
            if(cs){
                peak=std::max(peak,unsigned(d.occupancy));
                raw_peak=std::max(raw_peak,unsigned(d.raw_peak));
                left_peak=std::max(left_peak,unsigned(d.cam_peak>>8));
                right_peak=std::max(right_peak,unsigned(d.cam_peak&255));
                need(peak<=32&&left_peak<=16&&right_peak<=16&&raw_peak<=32768,"buffer or FIFO");
                if(commit){
                    std::fprintf(stderr,"FRAME %u %llu %u %u %u %u %u %u\n",id,(unsigned long long)d.o_mono_time-1,
                        unsigned(d.o_lamps),hash,regions,d.o_published,d.o_lost,unsigned(d.o_faults));
                    if(done==target)after=video.fields;
                }
            }
            if(ct){
                if(d.o_tx_en){
                    if(!active){
                        need(!packets||mac_clocks-prev_mac>=1506,"short gap");
                        prev_mac=mac_clocks;octets=0;active=true;
                    }
                    need(std::putchar(d.o_octet)!=EOF,"output");octets++;bytes++;
                }else if(active){
                    need(octets==1494,"Ethernet byte count");packets++;active=false;
                }
            }
        }
        d.clk=d.tx=d.pix=d.cam1_pclk=d.cam2_pclk=0;d.eval();
        if(cs)sys+=SYS;
        if(ct){mac+=TX;mac_clocks++;}
        if(cp)video_t+=PIX;
        if(cl)cam1+=DVP;
        if(cr)cam2+=DVP;
        if(done==target&&packets>=target*1600&&video.fields>=after+2)break;
    }
    std::fprintf(stderr,"POST %u %u %u %u %u\n",d.queue_rejects,d.drop_count,
        unsigned(d.drop_reason),unsigned(d.o_faults),unsigned(d.err));
    std::fprintf(stderr,"TOTAL %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u\n",
        done,packets,bytes,peak,left_peak,right_peak,raw_peak,held,d.o_ok,d.o_lost,d.o_published,
        d.o_skipped,video.fields,abort_count,d.drop_count);
    const unsigned firstInvalid=done*1600;
    need(!active && done==target&&d.o_ok==done&&d.o_skipped==0&&d.o_published==done&&
         abort_count==unsigned(damage)&&d.drop_count==abort_count&&d.queue_rejects==abort_count&&
         d.o_lost==WARM+abort_count && d.o_faults==(damage?9:1)&&
         bytes==packets*1494 && packets>=firstInvalid && packets<=firstInvalid+(damage?1599:0)&&
         video.fields>=done&&fflush(stdout)==0,"terminal checks");
    d.final();return 0;
  }catch(const std::exception& e){
    std::fprintf(stderr,"FAIL %llu %s\n",(unsigned long long)ticks,e.what());return 1;
  }
}
