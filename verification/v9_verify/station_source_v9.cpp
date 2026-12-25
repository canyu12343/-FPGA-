// Test-only producer. Replays one OSC9 raster to the local test socket at VGA30.
// Never binds the camera port, reads a camera or writes to an external interface.
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <windows.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>
#include <cstring>
using Clock=std::chrono::steady_clock;
using Bytes=std::array<char,1440>;
static void need(bool b,const char* why){if(!b)throw std::runtime_error(why);}
static void be(char *p,unsigned long long v,int size){
    for(int k=size-1;k>=0;k--){p[k]=static_cast<char>(v&255);v>>=8;}
}
int main(int argc,char** argv){
    try{
        need(argc==3,"port and reference capture expected");
        int port=std::stoi(argv[1]);
        need(port>=1024 && port<=65535 && port!=52010,"test port");
        std::ifstream data(argv[2],std::ios::binary);
        std::vector<Bytes> payload(1600);
        for(auto& p:payload){
            char wire[1494];
            need(bool(data.read(wire,sizeof wire)) && !std::memcmp(wire+50,"OSC9",4),"reference frame");
            std::memcpy(p.data(),wire+50,p.size());
        }
        need(data.peek()==std::char_traits<char>::eof(),"exactly one frame");
        WSADATA wsa;
        need(!WSAStartup(MAKEWORD(2,2),&wsa),"winsock");
        SOCKET s=socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);
        need(s!=INVALID_SOCKET,"socket");
        sockaddr_in addr={};
        addr.sin_family=AF_INET;
        addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        need(!bind(s,reinterpret_cast<sockaddr*>(&addr),sizeof addr),"bind");
        addr.sin_port=htons(port);
        need(!connect(s,reinterpret_cast<sockaddr*>(&addr),sizeof addr),"connect");
        int n=sizeof addr;
        need(!getsockname(s,reinterpret_cast<sockaddr*>(&addr),&n),"source");
        std::cout << ntohs(addr.sin_port) << std::endl;
        std::string go;
        need(bool(std::getline(std::cin,go)) && go=="go","barrier");
        // Windows SDK ws2ipdef.h: UDP_SEND_MSG_SIZE. Test producer only.
        // One syscall schedules 40 ordinary datagrams, still 1440 bytes each.
        // https://learn.microsoft.com/en-us/windows/win32/api/ws2tcpip/nf-ws2tcpip-wsasetudpsendmessagesize
        static_assert(sizeof(Bytes)==1440);
        unsigned message=sizeof(Bytes);
        need(!setsockopt(s,IPPROTO_UDP,2,reinterpret_cast<char*>(&message),sizeof(message)),"UDP_SEND_MSG_SIZE");
        auto t0=Clock::now();
        for(int frame=0;frame<301;frame++){
            for(int i=0;i<1600;i++){
                if(i%40==0){
                    auto target=t0+std::chrono::nanoseconds((frame*1600LL+i)*1000000000LL/48000LL);
                    while(Clock::now()<target)YieldProcessor();
                }
                Bytes& p=payload[i];
                be(p.data()+4,1+frame,4);
                if(i==1599)be(p.data()+32,69723LL+900000LL*frame,8);
                if(i%40==39){
                    auto first=reinterpret_cast<const char*>(payload.data()+i-39);
                    need(send(s,first,40*1440,0)==40*1440,"incomplete datagrams");
                }
            }
        }
        std::cout.precision(10);
        std::cout << std::chrono::duration<double>(Clock::now()-t0).count() << std::endl;
        closesocket(s);
        WSACleanup();
    }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
