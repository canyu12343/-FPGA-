// Exercise the actual queue implementation, including its private event.
// No board address, fixed port, sensor data or encoded recordings are used.
#include "../../software/host_pc/geometry_v11/udp_queue.cpp"
#include <cstdio>
#include <initializer_list>
#include <stdexcept>

namespace {
struct Protocol {
    const char* magic;
    unsigned size, count, stride, version;
};
constexpr Protocol modes[]={{"OSC9",1440,1600,7,2},{"OSR1",1056,1600,5,3},{"OSR2",1312,1280,5,4}};

void require(bool ok,const char* what){
    if(!ok)throw std::runtime_error(what);
}

Packet make(const Protocol& mode,bool last,unsigned flags){
    Packet p{};
    p.peer=1;
    p.size=mode.size;
    auto* b=reinterpret_cast<unsigned char*>(p.data);
    for(unsigned i=0;i<p.size;++i)b[i]=static_cast<unsigned char>(31*i+mode.version);
    std::memcpy(b,mode.magic,4);
    const unsigned index=mode.count-(last?1:2);
    b[8]=index>>8; b[9]=index&255;
    b[10]=mode.count>>8; b[11]=mode.count&255;
    b[12]=2; b[13]=128; b[14]=1; b[15]=224;
    b[28]=flags|unsigned(last); b[29]=6; b[30]=mode.stride; b[31]=mode.version;
    return p;
}

void classify(){
    for(const auto& mode:modes){
        for(unsigned swap=0;swap<2;++swap)for(unsigned calibrated=0;calibrated<2;++calibrated){
            auto flags=12u|(swap<<4)|(calibrated<<1);
            const auto good=make(mode,true,flags);
            const bool old=good.size==PAYLOAD && (good.data[28]&1);
            require(old==(mode.version==2),"old counterexample changed");
            require(terminal_hint(good),"lost terminal");
            require(!terminal_hint(make(mode,false,flags)),"interior wake");
            for(int offset:{0,3,8,10,28,29,30,31}){
                auto bad=good;
                bad.data[offset]^=1;
                require(!terminal_hint(bad),"misleading header");
            }
            auto bad=good;
            bad.peer=0;
            require(!terminal_hint(bad),"foreign peer");
            for(auto len:{0u,31u,32u,mode.size-1,mode.size+1}){
                bad=good;
                bad.size=len;
                require(!terminal_hint(bad),"bad length");
            }
        }
    }
    // OSV9 also has a 1312-byte UDP body but is not an OSR2 datagram.
    auto osv=make(modes[2],true,14);
    std::memcpy(osv.data,"OSV9",4);
    require(!terminal_hint(osv),"wrong protocol");
    std::puts("classification passed; old terminal hints OSC9=1 OSR1=0 OSR2=0; current 1 1 1");
}

struct Net {
    Net(){
        WSADATA w{};
        require(!WSAStartup(MAKEWORD(2,2),&w),"startup");
    }
    ~Net(){WSACleanup();}
};
struct Local {
    SOCKET fd=INVALID_SOCKET;
    sockaddr_in addr{};
    Local(){
        int yes=1;
        const unsigned seed=unsigned(GetTickCount64())+GetCurrentProcessId();
        for(int i=0;i<32;++i){
            fd=WSASocketW(AF_INET,SOCK_DGRAM,IPPROTO_UDP,nullptr,0,WSA_FLAG_OVERLAPPED);
            require(fd!=INVALID_SOCKET,"loopback socket");
            addr.sin_family=AF_INET;
            addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
            // Keep even temporary binds outside the board protocol range.
            addr.sin_port=htons(static_cast<u_short>(55000u+(seed+unsigned(i))%10000u));
            int n=sizeof(addr);
            if(!setsockopt(fd,SOL_SOCKET,SO_EXCLUSIVEADDRUSE,
                           reinterpret_cast<const char*>(&yes),sizeof(yes)) &&
               !bind(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr)) &&
               !getsockname(fd,reinterpret_cast<sockaddr*>(&addr),&n)){
                unsigned port=ntohs(addr.sin_port);
                if(port>=55000 && port<65000)return;
            }
            closesocket(fd);
            fd=INVALID_SOCKET;
        }
        throw std::runtime_error("no isolated loopback port");
    }
    ~Local(){if(fd!=INVALID_SOCKET)closesocket(fd);}
};

void loopback(){
    Net net;
    Local rx,tx;
    Queue* q=static_cast<Queue*>(queue_open(rx.fd,INADDR_LOOPBACK,ntohs(tx.addr.sin_port),1024,16));
    require(q,"queue open");
    unsigned sent=0;
    try {
        auto push=[&](Packet p,bool wake){
            require(sendto(tx.fd,p.data,int(p.size),0,reinterpret_cast<sockaddr*>(&rx.addr),
                           sizeof(rx.addr))==int(p.size),"loopback send");
            ++sent;
            ULONGLONG deadline=GetTickCount64()+2000;
            while(q->wr.load(std::memory_order_acquire)<sent && !q->error.load() &&
                  GetTickCount64()<deadline)Sleep(1);
            require(q->wr.load()==sent && !q->error.load(),"queue stalled");
            // Observe the event directly, before queue_take() can mask the
            // missing event by polling its usual four-millisecond timeout.
            const DWORD value=WaitForSingleObject(q->event,wake?1000:4);
            require(value==(wake?WAIT_OBJECT_0:WAIT_TIMEOUT),"wrong event state");
            Packet actual{};
            require(queue_take(q,&actual,1)==1,"lost datagram");
            require(actual.size==p.size && actual.peer==1 &&
                    !std::memcmp(actual.data,p.data,p.size),"changed datagram");
        };
        for(const auto& mode:modes){
            push(make(mode,false,14),false);
            push(make(mode,true,14),true);
            auto wrong=make(mode,true,14);
            wrong.data[0]^=1;
            push(wrong,false);
        }
        // Misleading packets still reach the verifier. Ordinary batch
        // signalling must continue to work even when no terminal is sent.
        while(sent<32)push(make(modes[1],false,14),sent==31);
    } catch(...) {
        queue_close(q,nullptr);
        throw;
    }
    Stats stats{};
    int peak=queue_close(q,&stats);
    require(peak==1 && stats.packets==sent && !stats.unexpected && !stats.partial,"queue close");
    std::puts("loopback passed; 32 packets unchanged, three terminal events and one batch event");
}
}

int main(int argc,char** argv){
    try {
        require(argc==1 || (argc==2 && !std::strcmp(argv[1],"--loopback")),"arguments");
        classify();
        if(argc==2)loopback();
        return 0;
    } catch(const std::exception& e){
        std::fprintf(stderr,"terminal wake failed: %s\n",e.what());
        return 1;
    }
}
