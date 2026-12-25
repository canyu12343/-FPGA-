"""Windows counters for one wired interface, no configuration, address or payload."""
import ctypes as C
import sys
import time

U8,U32,U64=C.c_uint8,C.c_uint32,C.c_uint64


class Row(C.Structure):
    # netioapi.h MIB_IF_ROW2. Fixed-size alias, description and address
    # fields are just skipped. No strings leave the call.
    _fields_=[("luid",U64),("index",U32),("guid",U8*16),
        ("labels",U8*1028),("n",U32),("address",U8*64),("mtu",U32),("kind",U32),
        ("tunnel",U32),("medium",U32),("physical",U32),("access",U32),("direction",U32),
        ("flags",U8),("oper",U32),("admin",U32),("state",U32),("network",U8*16),
        ("connection",U32),("tx_bps",U64),("rx_bps",U64),("octets",U64),("rx",U64),
        ("other",U64),("drops",U64),("errors",U64),("rest",U64*13)]


class Cable:
    def __init__(self,index):
        if sys.platform!="win32" or not 0<index<2**31:
            raise ValueError("Windows interface index")
        if C.sizeof(Row)!=1352 or Row.rx.offset!=1216:
            raise ValueError("netioapi ABI")
        self.get=C.WinDLL("iphlpapi",winmode=0x800).GetIfEntry2
        self.get.argtypes=[C.POINTER(Row)]
        self.get.restype=U32
        self.index=index
        self.luid=None

    def read(self):
        v=Row()
        v.index=self.index
        code=self.get(C.byref(v))
        if code:raise OSError(code,"GetIfEntry2")
        if self.luid is None:self.luid=v.luid
        if v.luid!=self.luid or v.kind!=6 or v.oper!=1 or v.rx_bps<10**9 or v.mtu<1500:
            raise RuntimeError("expected same active gigabit Ethernet")
        return dict(t=time.perf_counter(),**{k:getattr(v,k) for k in ("rx","octets","drops","errors")})


if __name__=="__main__":
    cable=Cable(int(sys.argv[1]))
    a=cable.read()
    time.sleep(1.)
    b=cable.read()
    print({k:b[k]-a[k] for k in a})
