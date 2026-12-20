// OSC9 receive spool for Win64. One writer, one reader. No frame decoding,
// simulation data, admin privileges, address changes, or network transmissions.
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <windows.h>
#include <process.h>
#include <atomic>
#include <cstring>
#include <cstdint>
#include <new>

namespace {
constexpr unsigned N=8192;
struct Packet {
    double seconds;
    uint32_t size;
    uint32_t peer;
    char data[1440];
};
static_assert(sizeof(Packet)==1456 && sizeof(SOCKET)==8,"Win64 packet ABI");
struct Ring {
    SOCKET fd;
    HANDLE event=nullptr;
    HANDLE worker=nullptr;
    uint32_t ipv4;
    uint16_t port;
    double freq;
    alignas(64) std::atomic<unsigned> wr{0};
    alignas(64) std::atomic<unsigned> rd{0};
    alignas(64) std::atomic<unsigned> peak{0};
    std::atomic<int> failure{0};
    std::atomic<bool> stop{false};
    Packet q[N];
};

unsigned __stdcall receive(void* raw) {
    Ring& r=*static_cast<Ring*>(raw);
    unsigned hi=0,pos=0;
    while(!r.stop.load(std::memory_order_acquire)){
        // No silent overwriting. If the host stops keeping up, fail closed.
        if(pos-r.rd.load(std::memory_order_acquire)>=N){r.failure.store(WSAENOBUFS);break;}
        Packet& p=r.q[pos&(N-1)];
        sockaddr_in from{};
        int len=sizeof from;
        int n=recvfrom(r.fd,p.data,sizeof p.data,0,reinterpret_cast<sockaddr*>(&from),&len);
        if(n==SOCKET_ERROR) {
            const int err=WSAGetLastError();
            if(err==WSAETIMEDOUT || err==WSAEWOULDBLOCK)continue;
            if(err!=WSAEMSGSIZE){r.failure.store(err);break;}
            n=0; // An oversized message is an invalid packet, never a truncated valid one.
        }
        LARGE_INTEGER now;
        QueryPerformanceCounter(&now);
        p.seconds=double(now.QuadPart)/r.freq;
        p.size=uint32_t(n);
        p.peer=(from.sin_family==AF_INET && from.sin_addr.s_addr==r.ipv4 && from.sin_port==r.port);
        if(n!=int(sizeof p.data))std::memset(p.data+n,0,sizeof p.data-n);
        const bool terminal=n==1440 && (p.data[28]&1);
        ++pos;
        r.wr.store(pos,std::memory_order_release);
        unsigned used=pos-r.rd.load(std::memory_order_acquire);
        if(used>hi){hi=used;r.peak.store(hi);}
        if(terminal || (pos&31)==0)SetEvent(r.event);
    }
    SetEvent(r.event);
    return 0;
}
}

#define API extern "C" __declspec(dllexport)
API void* osc9_open(uint64_t fd,uint32_t addr,uint16_t port){
    LARGE_INTEGER hz;
    if(!QueryPerformanceFrequency(&hz))return nullptr;
    Ring* r=new(std::nothrow) Ring;
    if(!r)return nullptr;
    r->fd=SOCKET(fd);
    r->ipv4=htonl(addr);
    r->port=htons(port);
    r->freq=double(hz.QuadPart);
    DWORD timeout=35;
    if(setsockopt(r->fd,SOL_SOCKET,SO_RCVTIMEO,reinterpret_cast<char*>(&timeout),sizeof timeout)) {
        delete r;return nullptr;
    }
    r->event=CreateEventW(nullptr,FALSE,FALSE,nullptr);
    if(!r->event){delete r;return nullptr;}
    r->worker=reinterpret_cast<HANDLE>(_beginthreadex(nullptr,0,receive,r,0,nullptr));
    if(!r->worker){CloseHandle(r->event);delete r;return nullptr;}
    return r;
}

API int osc9_take(void* ctx,void* dst,unsigned limit){
    auto& r=*static_cast<Ring*>(ctx);
    if(limit==0 || limit>N || !dst)return -WSAEINVAL;
    unsigned tail=r.rd.load(std::memory_order_relaxed);
    if(r.wr.load(std::memory_order_acquire)-tail<32)WaitForSingleObject(r.event,4);
    if(int err=r.failure.load())return -err;
    unsigned available=r.wr.load(std::memory_order_acquire)-tail;
    unsigned count=available<limit ? available:limit;
    unsigned slot=tail&(N-1);
    unsigned first=(slot+count<=N)?count:N-slot;
    std::memcpy(dst,r.q+slot,size_t(first)*sizeof(Packet));
    if(first<count)std::memcpy(static_cast<char*>(dst)+size_t(first)*sizeof(Packet),r.q,size_t(count-first)*sizeof(Packet));
    r.rd.store(tail+count,std::memory_order_release);
    return int(count);
}

API unsigned osc9_close(void* ctx){
    auto& r=*static_cast<Ring*>(ctx);
    r.stop.store(true,std::memory_order_release);
    WaitForSingleObject(r.worker,INFINITE);
    auto value=r.peak.load();
    CloseHandle(r.worker);
    CloseHandle(r.event);
    delete &r;
    return value;
}
