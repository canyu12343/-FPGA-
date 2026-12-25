"""Synthetic Verilator profiles only. Never emitted by either PDS build script."""
import struct,zlib,binascii
from dot_worker import table,make_stimulus
CID=0xFADE0001


def vector(warp=False):
    s,h=table(False)
    if not warp:return s,h
    # Left reads (x+.25,y+3.5), right reads (x+1.25,y+4.5).
    payload=b"".join(struct.pack("<4h",x*256+4,y*256+56,x*256+20,y*256+72)
                     for y in range(31) for x in range(41))
    blob=bytearray()
    for i in range(0,len(payload),1024):
        b=payload[i:i+1024]
        p=struct.pack("<HBBHH",0x55aa,16,1,i//1024,len(b))+b
        blob+=p+struct.pack("<H",binascii.crc_hqx(p,65535))
    s=s.replace("V9_LOOKAHEAD_Y=1;","V9_LOOKAHEAD_Y=5;").replace("435594a2",f"{zlib.crc32(payload):08x}")
    s=s.replace("32'h09000001",f"32'h{CID:08x}").replace("32'h00000000",f"32'h{CID:08x}")
    assert len(blob)==10268 and s.count("fade0001")==2
    return s,"".join(f"{b:02x}\n" for b in blob)


def stimulus(warp):
    v=make_stimulus(27,False)
    if not warp:return bytes(v)
    # Move the right image one pixel down/right. The independent sampling
    # offsets should cancel exactly on the rectified interior.
    n=640*480
    o=v.copy()
    for f in range(3):
        a=(2*f+1)*n
        for j in range(480):
            start=a+max(0,j-1)*640
            row=v[start:start+640]
            o[a+j*640:a+j*640+640]=row[:1]+row[:639]
    return bytes(o)


def harness(s,warp):
    def replace(a,b):
        nonlocal s
        assert s.count(a)==1,a
        s=s.replace(a,b)
    replace("if(u<32 || f==frames+1)return;\n        u-=32;", """const int lead=(mode==5?30432:32);
        if(u<lead || f==frames+1)return;
        u-=lead;""")
    replace("int n=0,j=0,id=0", "int waiting=0,deferred=0,depth=0,lamp=-1,n=0,j=0,id=0")
    replace("if(d.request || d.commit", """if(lamp>=0){check(int(d.lamps)==lamp,"hardware LED at commit");lamp=-1;}
        if(d.held){waiting++;depth=std::max(depth,waiting);}else waiting=0;
        if(d.launch && d.held)deferred++;
        if(d.request || d.commit""")
    replace('if(d.commit){',"""if(d.commit){
            lamp="""+("int(d.proposed);" if warp else "0;")+"""
            std::printf("lamp for %d = %d, cert=%d\\n",id,lamp,d.status);""")
    replace('check(!m.bytes &&',"""std::printf("deferred=%d wait_peak=%d\\n",m.deferred,m.depth);
        if(mode==5)check(m.deferred>=frames-1 && m.depth>0 && m.depth<18500,"untested boundary");
        check(!m.bytes &&""")
    if warp:
        replace("bool inside=(j%640<639 && j/640<479);","")
        replace("int lum=eye?d.rc:d.lc,ex=inside?expected(id,eye,j):0;","""int px=j%640+eye,py=j/640+3+eye;
                int lum=eye?d.rc:d.lc,ex=0;
                if(px<639 && py<479){
                    int p=py*640+px;
                    ex=(3*expected(id,eye,p)+expected(id,eye,p+1)+
                        3*expected(id,eye,p+640)+expected(id,eye,p+641)+4)/8;
                }""")
        replace("identity remap","fractional asymmetric remap")
    return s


def ports(s):
    old="output ack,pub,active,request,output line_ok"
    assert s.count(old)==1
    return s.replace(old,old+",held,output [2:0] lamps,proposed,output [15:0] status").replace(
        "    assign dline=", """    assign held=dut.engine.ticket_hold;
    assign lamps=led[2:0];
    assign proposed=dut.engine.monitor.next_leds;
    assign status=dut.engine.monitor.status;
    assign dline=""")

