// Local anonymous stream only. Never send images or disparity bytes to a file.
#include "Vtb_grid_replay.h"
#include "verilated.h"
#include <fcntl.h>
#include <io.h>
#include <cstdint>
#include <cstdio>
#include <vector>

double sc_time_stamp() { return 0.; }  // no delays in this synchronous design
constexpr unsigned W=640, N=W*480;
int main(int argc, char** argv) {
    if (argc!=1 || _setmode(_fileno(stdin),_O_BINARY)<0 ||
            _setmode(_fileno(stdout),_O_BINARY)<0) return 2;
    FILE* src=stdin;
    FILE* out=stdout;
    VerilatedContext ctx;
    ctx.threads(1);
    Vtb_grid_replay m(&ctx);
    std::vector<uint8_t> camera(2*N), in(2*N), bytes(3*N);
    unsigned tx=0,rx=0,t=0,bad=0;
    unsigned ack=0;
    m.rst=1;
    m.rx=m.start_packet=m.end_packet=m.payload=0;
    m.launch=m.permit=m.sof=m.eol=m.raw_l=m.raw_r=0;
    m.current_id=0;
    auto step=[&]() {
        m.clk=0; m.eval();
        const bool accept=m.fire;
        m.clk=1; m.eval();
        if (accept) ++tx;
        if (m.rst) return true;
        if(m.grid_fault) return false;
        if(m.acknowledge) ++ack;
        ++t;
        if (m.loc_bad) ++bad;
        if (m.send) {
            uint64_t word=m.result;
            if (rx>=N || m.first!=(rx==0) || m.last!=(rx%W==W-1) ||
                uint8_t(word)!=in[2*rx] || uint8_t(word>>8)!=in[2*rx+1] ||
                m.ofid!=m.current_id) {
                fprintf(stderr,"remap mismatch at address=%u timing=%u seq=%u\n",
                        rx,t,m.current_id);
                return false;
            }
            for (unsigned k=0;k<3;k++) bytes[3*rx+k]=uint8_t(word>>(16+8*k));
            ++rx;
        }
        if (ctx.gotFinish() || m.join_errors || m.drops || m.fault || t>1500200) {
            fprintf(stderr,"timeout or fault tx=%u rx=%u join=%u drops=%u axial=%u done=%u\n",
                    tx,rx,m.join_errors,m.drops,m.fault,m.done);
            return false;
        }
        return true;
    };
    for (int i=0;i<16;i++) if(!step()) return 4;
    m.rst=0;
    // Ten complete data packets, including the real packet headers and checksums.
    // The 10,168 byte control net is delivered before any valid image pixel.
    for(unsigned packet=0;packet<10;packet++) {
        const unsigned length=packet==9 ? 962:1034;
        for(unsigned j=0;j<length;j++) {
            int value=fgetc(src);
            if(value==EOF) return 13;
            m.rx=1;
            m.start_packet=j==0;
            m.end_packet=j==length-1;
            m.payload=uint8_t(value);
            if(!step()) return 14;
        }
        m.rx=m.start_packet=m.end_packet=0;
        // The framer checks packet CRC first, then drains its staging RAM
        // a byte at a time. Acknowledge coincides with the final write.
        for(unsigned j=0;j<2048 && ack==packet;j++) if(!step()) return 15;
        if(ack!=packet+1) {
            fprintf(stderr,"ack timeout packet=%u ack=%u\n",packet,ack);
            return 16;
        }
        for(unsigned j=0;j<4;j++) if(!step()) return 15;
    }
    for(unsigned j=0;j<4096 && !m.installed;j++) if(!step()) return 17;
    if(!m.installed || m.grid_fault || ack!=10) return 18;
    for(unsigned j=0;j<16;j++) if(!step()) return 19;
    fprintf(stderr,"GRID installed ack=%u\n",ack);
    for (unsigned i=1;i<=8;i++) {
        tx=rx=t=bad=0;
        if(fread(camera.data(),1,camera.size(),src)!=camera.size()) return 20;
        if (fread(in.data(),1,in.size(),src)!=in.size()) return 5;
        m.current_id=i;
        m.launch=1;
        if(!step()) return 6;
        m.launch=0;
        while(tx<N || rx<N || m.done<i) {
            m.permit=tx<N;
            m.sof=tx==0;
            m.eol=tx<N && tx%W==W-1;
            if(tx<N) { m.raw_l=camera[2*tx]; m.raw_r=camera[2*tx+1]; }
            if(!step()) return 7;
        }
        m.permit=m.sof=m.eol=0;
        for (int j=0;j<16;j++) if(!step()) return 8;
        if (tx!=N || rx!=N || m.done!=i || m.admitted!=i) return 9;
        if (fwrite(bytes.data(),1,bytes.size(),out)!=bytes.size()) return 10;
        fprintf(stderr,"PASS frame=%u tx=%u rx=%u cycles=%u loc_bad_cycles=%u\n",i,tx,rx,t,bad);
        fflush(stderr);
    }
    m.final();
    if (fgetc(src)!=EOF || ferror(src)) return 11;
    fclose(src);
    return fclose(out)==0 ? 0:12;
}
