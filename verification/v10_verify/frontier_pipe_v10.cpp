// Anonymous pipe in, one numeric summary per frame out. No image or waveform output.
#include "Vfrontier_locator_v10.h"
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <vector>
#include <array>
#include <fcntl.h>
#include <io.h>
using namespace std;
using chip=Vfrontier_locator_v10;
using u32=uint32_t;
static double ticks=0;
double sc_time_stamp(){return ticks;}
constexpr int W=TEST_W, H=TEST_H,N=W*H;
static void one(chip& c){
    ticks++;c.clk=0;c.eval();ticks++;c.clk=1;c.eval();
}
static void need(bool ok,const char* s){if(!ok)throw runtime_error(s);}
int main(){
 try{
    _setmode(_fileno(stdin),_O_BINARY);
    VerilatedContext ctx;ctx.threads(1);
    auto ptr=make_unique<chip>(&ctx);
    auto& t=*ptr;
    t.rst_n=0;t.in_valid=t.in_sof=t.in_eol=0;t.in_disp_q4=0;t.in_fg=0;
    t.cfg_min_area=16;t.cfg_d_max_q4=6080;t.cfg_d_min_q4=64;
    t.cfg_plane_en=0;t.cfg_plane_a_q16=0;t.cfg_plane_b_q16=0;
    t.cfg_plane_c_q16=0;t.cfg_plane_margin_q4=0;t.cfg_iir_en=0;
    for(int i=0;i<10;i++)one(t);
    t.rst_n=1;
    array<u32,10> cfg{};
    vector<uint16_t> img(N);
    int num=0;
    for(;;){
        size_t n=fread(cfg.data(),1,40,stdin);
        if(n==0 && feof(stdin))break;
        need(n==40 && cfg[0]==0x43563130 && cfg[1]==W && cfg[2]==H,"bad parameters");
        need(fread(img.data(),2,N,stdin)==N,"short raster");
        const unsigned opt=cfg[3];
        t.cfg_d_min_q4=cfg[4]&0xffff;t.cfg_d_max_q4=cfg[4]>>16;
        t.cfg_min_area=cfg[5]&0xffff;t.cfg_plane_margin_q4=cfg[5]>>16;
        t.cfg_plane_a_q16=cfg[6]&0xffffff;t.cfg_plane_b_q16=cfg[7]&0xffffff;
        t.cfg_plane_c_q16=cfg[8];t.cfg_plane_en=opt&1;t.cfg_iir_en=(opt>>1)&1;
        unsigned rnd=cfg[9];
        for(int k=0;k<N;k++){
            rnd=1664525u*rnd+1013904223u;
            if((opt&4) && (rnd>>28)==0){
                t.in_valid=0;one(t);
            }
            t.in_valid=1;t.in_sof=(k==0);t.in_eol=k%W==W-1;
            if((opt&8) && k==W-1)t.in_eol=0;
            if((opt&16) && k==W+1){
                t.cfg_min_area=65535;t.cfg_d_max_q4=0;
                t.cfg_plane_margin_q4=60000;t.cfg_iir_en=0;
                t.cfg_plane_en=0;t.cfg_plane_a_q16=12;t.cfg_plane_c_q16=0;
            }
            t.in_disp_q4=img[k];t.in_fg=(img[k]!=0 && img[k]<6144);
            one(t);
            need(!t.out_valid,"early completion");
        }
        t.in_valid=t.in_sof=t.in_eol=0;
        int latency=0;
        do{
            one(t);
            need(++latency<=W+1240,"frame timeout");
        }while(!t.out_valid);
        need(t.out_ccl_done && !t.out_lbl_overflow &&
             t.out_result_valid==!t.out_frame_invalid && t.out_frame_error==t.out_frame_invalid &&
             t.out_found==(t.out_obj_valid&1),"invalid validity flags");
        need(t.out_x0==(t.out_obj_x0&4095) && t.out_x1==(t.out_obj_x1&4095) &&
             t.out_y0==(t.out_obj_y0&4095) && t.out_y1==(t.out_obj_y1&4095) &&
             t.out_area==(t.out_obj_area[0]&0xfffff) && t.out_x_mm==t.out_obj_x_mm[0] &&
             t.out_y_mm==t.out_obj_y_mm[0] && t.out_z_mm==t.out_obj_z_mm[0],"primary mismatch");
        printf("RESULT %d %d %u %u %u %u %u",num++,latency,unsigned(t.out_fg_pix_cnt),
                unsigned(t.out_components),unsigned(t.out_stat_crc),unsigned(t.out_err_flags),
                unsigned(t.out_obj_valid));
        for(int j=0;j<4;j++){
            u32 area=0;
            for(int i=0;i<20;i++){
                int pos=j*20+i;
                area|=((t.out_obj_area[pos>>5]>>(pos&31))&1)<<i;
            }
            auto cut=[&](uint64_t z){return unsigned((z>>(12*j))&4095);};
            printf(" %u %u %u %u %u %d %d %d",cut(t.out_obj_x0),cut(t.out_obj_y0),
                   cut(t.out_obj_x1),cut(t.out_obj_y1),area,int32_t(t.out_obj_x_mm[j]),
                   int32_t(t.out_obj_y_mm[j]),int32_t(t.out_obj_z_mm[j]));
        }
        putchar('\n');fflush(stdout);one(t);
        need(!t.out_valid,"duplicate completion");
    }
    need(num>0,"empty");
    t.final();
    puts("DRAINED");
    return 0;
 }catch(const exception& e){
    fprintf(stderr,"FRONTIER ERROR %s\n",e.what());
    return 1;
 }
}
