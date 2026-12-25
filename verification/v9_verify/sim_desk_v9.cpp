// Stream-level independent recorder. No labels, dimensions, reference plane
// or expected coordinates are passed to the simulated locator.
#include "Vdesk_locator_v9.h"
#include "verilated.h"
#include <iostream>
#include <fstream>
#include <vector>
#include <stdexcept>
#include <cstdint>
using namespace std;
static uint64_t stamp=0;
double sc_time_stamp(){return static_cast<double>(stamp);}
static void require(bool b,const char*s){if(!b)throw runtime_error(s);}
template<class T> uint32_t field(const T&bus,int offset,int width){
    uint32_t v=0;
    for(int b=0;b<width;b++)v|=((bus[(offset+b)/32]>>((offset+b)%32))&1u)<<b;
    return v;
}
int main(int argc,char**argv){
    VerilatedContext context;
    context.threads(1);
    Vdesk_locator_v9 d(&context);
    ifstream input("q.bin",ios::binary);
    ofstream out("masks.bin",ios::binary);
    require(input.good() && out.good(),"files");
    int cycle=0;
    auto step=[&](){
        d.clk=0;++stamp;d.eval();d.clk=1;++stamp;d.eval();++cycle;
        require(!context.gotFinish(),"early termination");
    };
    auto reset=[&](){
        d.in_valid=d.in_sof=d.in_eol=d.in_q=d.in_conf=0;
        d.rst_n=0;step();step();step();d.rst_n=1;step();
        require(!(d.sample_valid||d.out_valid||d.out_found||d.out_obj_valid),"reset");
    };
    reset();
    int n=0;
    const int size=640*480;
    vector<uint32_t> data(size);
    while(true){
        uint32_t mode;
        input.read((char*)&mode,sizeof mode);
        if(!input.gcount())break;
        require(input.gcount()==sizeof mode,"mode");
        input.read((char*)data.data(),size*sizeof(uint32_t));
        require(input.gcount()==size*sizeof(uint32_t),"pixels");
        int ns=0,nout=0,begin=cycle,first=0,eot=0,done=0,late=0;
        int count=0,assigned=0;
        uint32_t rng=0x81257u+43*n;
        const int limit=(mode==4?640*412+55:size);
        auto tick=[&](){
            step();
            if(d.sample_valid){
                require(!nout && ns<76800,"extra samples");
                require(d.sample_sof==(ns==0) && d.sample_eol==(ns%320==319) && d.sample_last==(ns==76799),"raster");
                if(!ns)first=cycle;
                if(ns==76799)eot=cycle;
                const uint16_t q=d.sample_q;
                require(d.sample_fg==(q!=65535),"fg code");
                require(q==65535 || q<=6080,"outside range");
                count+=(q!=65535);
                assigned+=(q!=65535 && q!=0);
                if(mode!=4)out.write((const char*)&q,sizeof q);
                ns++;
            } else require(!d.sample_last && !d.sample_eol && !d.sample_sof,"orphan flags");
            require(d.out_ccl_done==d.out_valid && d.out_result_valid==(d.out_valid&&!d.out_frame_invalid),"token");
            if(d.out_valid){
                nout++;done=cycle;
                require(nout==1 && ns==76800 && mode!=4,"result order");
                require(d.out_fg_pix_cnt==assigned,"measured count");
                require(d.out_found==(d.out_obj_valid&1) && d.out_frame_invalid==!!d.out_err_flags,"validity");
                require(!d.out_frame_invalid||(!d.out_found && !d.out_obj_valid),"invalid leak");
                for(int k=0;k<4;k++){
                    int x0=(d.out_obj_x0>>(12*k))&4095, y0=(d.out_obj_y0>>(12*k))&4095;
                    int x1=(d.out_obj_x1>>(12*k))&4095, y1=(d.out_obj_y1>>(12*k))&4095;
                    int area=field(d.out_obj_area,k*20,20);
                    int32_t X=d.out_obj_x_mm[k],Y=d.out_obj_y_mm[k],Z=d.out_obj_z_mm[k];
                    if(!k)require(x0==d.out_x0 && y0==d.out_y0 && x1==d.out_x1 && y1==d.out_y1 &&
                                 area==d.out_area && X==int32_t(d.out_x_mm) && Y==int32_t(d.out_y_mm) &&
                                 Z==int32_t(d.out_z_mm),"primary");
                    if(!(d.out_obj_valid&(1<<k)))require(!(x0|y0|x1|y1|area|X|Y|Z),"stale slot");
                    else cout<<"R "<<n<<" "<<k<<" "<<x0<<" "<<y0<<" "<<x1<<" "<<y1<<" "<<area
                             <<" "<<X<<" "<<Y<<" "<<Z<<'\n';
                }
            }
        };
        for(int j=0;j<limit;j++){
            int pause=0;
            rng=1664525*rng+1013904223;
            if(mode==1 && j>0)pause=((rng&15)==3?int((rng>>8)&7):0);
            if(mode==2 && (j%640)==0 && j)pause=1160;
            if(mode==7 && j==640*357)pause=110000;
            d.in_valid=0;d.in_sof=d.in_eol=1;d.in_q=6360;d.in_conf=2;
            while(pause-->0)tick();
            d.in_valid=1;d.in_sof=(j==0);d.in_eol=(j%640==639)^(mode==3 && j==932);
            d.in_q=data[j]&65535;d.in_conf=(data[j]>>16)&255;
            tick();
        }
        const int last=cycle;
        if(mode==4){require(!nout && ns>0,"partial");reset();cout<<"A "<<n<<" "<<ns<<endl;n++;continue;}
        d.in_valid=0;d.in_sof=0;d.in_eol=0;
        while(!nout && cycle-last<54000)tick();
        require(nout==1 && first>begin && done>last && eot>last && ns==76800,"tail timeout");
        for(int i=0;i<9;i++)tick();
        cout<<"F "<<n<<" "<<int(d.plane_ok)<<" "<<int(d.plane_code)<<" "<<int(d.plane_score)
            <<" "<<int(d.sample_error)<<" "<<int(d.out_err_flags)<<" "<<int(d.out_obj_valid)
            <<" "<<count<<" "<<assigned<<" "<<first-begin<<" "<<eot-last<<" "<<done-last<<endl;
        ++n;
    }
    out.flush();
    require(out.good() && n>0,"output");
    d.final();
    cout<<"DONE "<<n<<endl;
    return 0;
}
