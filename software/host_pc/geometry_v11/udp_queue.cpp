// Single socket, single producer, single consumer. Every packet stays intact.
// Port completions can arrive out of order. Retire in submission order only.
// Never change network settings. The caller binds the private receiving socket.
#define WIN32_LEAN_AND_MEAN
#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0601
#endif
#include <winsock2.h>
#include <windows.h>
#include <process.h>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <new>
#include <type_traits>

namespace {
constexpr unsigned MAX_DEPTH=512, GROUP=128, PAYLOAD=1440;
struct Packet {
    double seconds;
    uint32_t size,peer;
    char data[PAYLOAD];
};
// A wake hint only. The consumer still receives the original datagram and
// verifies every field, the completed frame and XYZ before publication.
inline bool terminal_hint(const Packet& p){
    if(!p.peer || p.size<32)return false;
    const auto* h=reinterpret_cast<const unsigned char*>(p.data);
    if(!(h[28]&1u) || h[29]!=6)return false;
    const unsigned index=(unsigned(h[8])<<8)|h[9];
    const unsigned count=(unsigned(h[10])<<8)|h[11];
    if(index+1!=count)return false;
    if(p.size==PAYLOAD && h[30]==7 && h[31]==2)return !std::memcmp(h,"OSC9",4);
    if(h[30]!=5)return false;
    if(p.size==1056 && count==1600 && h[31]==3)return !std::memcmp(h,"OSR1",4);
    if(p.size==1312 && count==1280 && h[31]==4)return !std::memcmp(h,"OSR2",4);
    return false;
}
struct Ticket {
    OVERLAPPED ov;
    WSABUF buf;
    sockaddr_in from;
    DWORD flags;
    int addr_len;
    bool ready;
    Packet msg;
};
static_assert(sizeof(Packet)==1456 && sizeof(SOCKET)==8,"unexpected packet ABI");
static_assert(std::is_standard_layout<Ticket>::value&&offsetof(Ticket,ov)==0,"ticket ABI");
struct Stats {
    uint64_t posts,notifications,partial,calls,ready_peak,unexpected,packets,cancelled;
};
struct Queue {
    SOCKET fd;
    HANDLE iocp=nullptr,event=nullptr,thread=nullptr;
    uint32_t ip;
    uint16_t port;
    unsigned cap,depth,live=0;
    double freq;
    Stats metrics{};
    alignas(64) std::atomic<unsigned> wr{0};
    alignas(64) std::atomic<unsigned> rd{0};
    std::atomic<int> error{0};
    std::atomic<bool> stop{false};
    unsigned peak=0;
    Packet* q=nullptr;
    Ticket ticket[MAX_DEPTH];
};
inline void fail(Queue& r,int error){
    int expect=0;
    r.error.compare_exchange_strong(expect,error?error:WSAEFAULT);
}
inline bool submit(Queue& r,Ticket& t){
    t.ov={};
    t.buf={PAYLOAD,t.msg.data};
    t.addr_len=sizeof(t.from);
    t.flags=0;
    t.from={};
    t.ready=false;
    ++r.metrics.posts;
    int a=WSARecvFrom(r.fd,&t.buf,1,nullptr,&t.flags,reinterpret_cast<sockaddr*>(&t.from),
                      &t.addr_len,&t.ov,nullptr);
    if(a==SOCKET_ERROR){
        int e=WSAGetLastError();
        if(e==WSAEMSGSIZE){
            t.ready=true;
            t.msg.size=0;
            ++r.metrics.partial;
            return true;
        }
        if(e!=WSA_IO_PENDING){fail(r,e);return false;}
    }
    // An immediate successful receive also has exactly one queued notification.
    ++r.live;
    return true;
}
inline bool wait_entries(Queue& r,bool closing){
    OVERLAPPED_ENTRY list[GROUP];
    ULONG n=0;
    if(!GetQueuedCompletionStatusEx(r.iocp,list,GROUP,&n,closing?100:6,FALSE)){
        DWORD status=GetLastError();
        if(status!=WAIT_TIMEOUT)fail(r,int(status));
        return false;
    }
    ++r.metrics.calls;
    if(n>r.metrics.ready_peak)r.metrics.ready_peak=n;
    for(unsigned i=0;i<n;++i){
        auto& e=list[i];
        auto& t=*reinterpret_cast<Ticket*>(e.lpOverlapped);
        --r.live;
        ++r.metrics.notifications;
        if(closing){++r.metrics.cancelled;continue;}
        DWORD count=e.dwNumberOfBytesTransferred;
        if(e.Internal!=0){
            DWORD flags=0;
            if(!WSAGetOverlappedResult(r.fd,&t.ov,&count,FALSE,&flags)){
                int code=WSAGetLastError();
                if(code!=WSAEMSGSIZE){
                    fail(r,code);
                    ++r.metrics.unexpected;
                }else ++r.metrics.partial;
                count=0;
            }
        }
        if(count>PAYLOAD||t.addr_len!=int(sizeof(t.from)))fail(r,WSAEFAULT);
        t.msg.size=count;
        t.ready=true;
    }
    return true;
}
unsigned __stdcall pump(void* ptr){
    Queue& r=*static_cast<Queue*>(ptr);
    unsigned index=0,out=0;
    for(unsigned i=0;i<r.depth&&!r.stop.load();++i)if(!submit(r,r.ticket[i]))break;
    while(!r.stop.load(std::memory_order_acquire)&&!r.error.load()){
        if(!r.ticket[index].ready){
            if(!r.live){fail(r,WSAEFAULT);break;}
            if(!wait_entries(r,false)||r.error.load())continue;
        }
        unsigned packets=0;
        bool end=false;
        LARGE_INTEGER stamp;
        QueryPerformanceCounter(&stamp);
        const double seconds=double(stamp.QuadPart)/r.freq;
        while(packets<GROUP&&r.ticket[index].ready&&!r.stop.load()){
            const unsigned tail=r.rd.load(std::memory_order_acquire);
            unsigned used=out-tail;
            if(used>=r.cap){fail(r,WSAENOBUFS);break;}
            Ticket& t=r.ticket[index];
            auto& p=t.msg;
            p.seconds=seconds;
            p.peer=(t.from.sin_family==AF_INET && t.from.sin_addr.s_addr==r.ip && t.from.sin_port==r.port);
            if(p.size<PAYLOAD)std::memset(p.data+p.size,0,PAYLOAD-p.size);
            end|=terminal_hint(p);
            r.q[out&(r.cap-1)]=p;
            ++out;
            ++packets;
            if(used+1>r.peak)r.peak=used+1;
            index=(index+1)&(r.depth-1);
            if(!submit(r,t))break;
        }
        if(packets){
            r.metrics.packets+=packets;
            unsigned before=r.wr.load(std::memory_order_relaxed);
            r.wr.store(out,std::memory_order_release);
            if(end||((out^before)&~31u))SetEvent(r.event);
        }
    }
    SetEvent(r.event);
    // This worker owns all overlapping reads. Do not recycle any storage
    // until every outstanding completion has been dequeued, even on close.
    while(r.live){
        if(!CancelIoEx(reinterpret_cast<HANDLE>(r.fd),nullptr)){
            DWORD status=GetLastError();
            if(status!=ERROR_NOT_FOUND)fail(r,int(status));
        }
        if(!wait_entries(r,true))Sleep(1);
    }
    return 0;
}
inline void release(Queue* p){
    if(p->thread)CloseHandle(p->thread);
    if(p->event)CloseHandle(p->event);
    if(p->iocp)CloseHandle(p->iocp);
    delete[] p->q;
    delete p;
}
}
#define API extern "C" __declspec(dllexport)
API void* queue_open(uint64_t fd,uint32_t host,uint16_t port,uint32_t capacity,uint32_t depth){
    if(capacity<1024||capacity>32768||(capacity&(capacity-1))||
       depth<2||depth>MAX_DEPTH||(depth&(depth-1)))return nullptr;
    LARGE_INTEGER hz;
    if(!QueryPerformanceFrequency(&hz))return nullptr;
    Queue* r=new(std::nothrow)Queue;
    if(!r)return nullptr;
    r->fd=SOCKET(fd);
    r->ip=htonl(host);
    r->port=htons(port);
    r->cap=capacity;
    r->depth=depth;
    r->freq=double(hz.QuadPart);
    r->q=new(std::nothrow)Packet[capacity];
    r->event=CreateEventW(nullptr,FALSE,FALSE,nullptr);
    if(!r->q||!r->event){release(r);return nullptr;}
    r->iocp=CreateIoCompletionPort(reinterpret_cast<HANDLE>(r->fd),nullptr,1,1);
    if(!r->iocp){release(r);return nullptr;}
    r->thread=reinterpret_cast<HANDLE>(_beginthreadex(nullptr,0,pump,r,0,nullptr));
    if(!r->thread){release(r);return nullptr;}
    return r;
}
API int queue_take(void* obj,void* dst,unsigned limit){
    if(!obj||!dst)return -WSAEINVAL;
    auto& r=*static_cast<Queue*>(obj);
    if(!limit||limit>r.cap)return -WSAEINVAL;
    unsigned tail=r.rd.load(std::memory_order_relaxed);
    if(r.wr.load(std::memory_order_acquire)-tail<32)WaitForSingleObject(r.event,4);
    if(int e=r.error.load())return -e;
    unsigned n=r.wr.load(std::memory_order_acquire)-tail;
    if(n>limit)n=limit;
    unsigned at=tail&(r.cap-1);
    unsigned first=(n+at<=r.cap)?n:r.cap-at;
    std::memcpy(dst,r.q+at,first*sizeof(Packet));
    if(first<n)std::memcpy(static_cast<char*>(dst)+first*sizeof(Packet),r.q,(n-first)*sizeof(Packet));
    r.rd.store(tail+n,std::memory_order_release);
    return int(n);
}
API int queue_close(void* obj,Stats* data){
    if(!obj)return -WSAEINVAL;
    auto& r=*static_cast<Queue*>(obj);
    r.stop.store(true,std::memory_order_release);
    WaitForSingleObject(r.thread,INFINITE);
    int peak=int(r.peak);
    if(data)*data=r.metrics;
    if(r.error.load() && !(r.error.load()==WSAENOBUFS&&r.peak==r.cap))peak=-r.error.load();
    release(&r);
    return peak;
}
