// Sequential rectified pairs. Only open files inside the caller's new trial.
#include "Vtb_metric_core.h"
#include "verilated.h"
#include <sys/stat.h>
#include <cstdint>
#include <cstdio>
#include <vector>

double sc_time_stamp() { return 0.; }  // no delays in this synchronous design
constexpr unsigned W=640, N=W*480;
int main(int argc, char** argv) {
    if (argc!=3) return 2;
    FILE* src=fopen(argv[1],"rb");
    struct stat info;
    if (stat(argv[2],&info)==0) return 12;
    FILE* out=fopen(argv[2],"wb");
    if (!src || !out) return 3;
    VerilatedContext ctx;
    ctx.threads(1);
    Vtb_metric_core m(&ctx);
    std::vector<uint8_t> in(2*N), bytes(3*N);
    unsigned tx=0,rx=0,t=0,bad=0;
    m.rst=1;
    m.launch=m.permit=m.sof=m.eol=m.raw_l=m.raw_r=0;
    m.current_id=0;
    auto step=[&]() {
        m.clk=0; m.eval();
        const bool accept=m.fire;
        m.clk=1; m.eval();
        if (accept) ++tx;
        if (m.rst) return true;
        ++t;
        if (m.loc_bad) ++bad;
        if (m.send) {
            uint64_t word=m.result;
            if (rx>=N || m.first!=(rx==0) || m.last!=(rx%W==W-1) ||
                uint8_t(word)!=in[2*rx] || uint8_t(word>>8)!=in[2*rx+1] ||
                m.ofid!=m.current_id) {
                fprintf(stderr,"output mismatch rx=%u first=%u eol=%u rgb=%04x expected=%02x%02x id=%u\n",
                        rx,m.first,m.last,unsigned(word&65535),in[2*(rx%N)+1],in[2*(rx%N)],m.ofid);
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
    for (unsigned i=1;i<=8;i++) {
        tx=rx=t=bad=0;
        if (fread(in.data(),1,in.size(),src)!=in.size()) return 5;
        m.current_id=i;
        m.launch=1;
        if(!step()) return 6;
        m.launch=0;
        while(tx<N || rx<N || m.done<i) {
            m.permit=tx<N;
            m.sof=tx==0;
            m.eol=tx<N && tx%W==W-1;
            if(tx<N) { m.raw_l=in[2*tx]; m.raw_r=in[2*tx+1]; }
            if(!step()) return 7;
        }
        m.permit=m.sof=m.eol=0;
        for (int j=0;j<16;j++) if(!step()) return 8;
        if (tx!=N || rx!=N || m.done!=i || m.admitted!=i) return 9;
        if (fwrite(bytes.data(),1,bytes.size(),out)!=bytes.size()) return 10;
        printf("PASS frame=%u tx=%u rx=%u cycles=%u loc_bad_cycles=%u\n",i,tx,rx,t,bad);
        fflush(stdout);
    }
    m.final();
    if (fgetc(src)!=EOF || ferror(src)) return 11;
    fclose(src);
    return fclose(out)==0 ? 0:12;
}
