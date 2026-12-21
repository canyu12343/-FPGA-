"""Correlate local Intel port counters with scheduled host traffic.

Bench use only, on the physically isolated PG200 cable. Windows network
configuration is never changed. Probe uses 8 bytes twice/s on a different
UDP port. The video MAC is TX-only and cannot consume commands or replies.
"""
import argparse,ctypes as ct,ipaddress,time,datetime as dt,struct,socket,json,sys
from pathlib import Path
U=ct.c_uint32
class IFROW(ct.Structure):
    _fields_=[("name",ct.c_wchar*256),("index",U),("kind",U),("mtu",U),("speed",U),("n",U),
              ("addr",ct.c_ubyte*8),("admin",U),("oper",U),("change",U),("rx",U),("unicast",U),
              ("multicast",U),("drop",U),("bad",U),("unknown",U),("tx",U),("tx_uni",U),
              ("tx_multi",U),("tx_drop",U),("tx_err",U),("qlen",U),("size",U),("description",ct.c_char*256)]
def get(index):
    row=IFROW()
    row.index=index
    err=ct.windll.iphlpapi.GetIfEntry(ct.byref(row))
    if err:raise OSError(err,"GetIfEntry")
    return row
def values(row):
    return {k:getattr(row,k) for k in ("index","mtu","speed","admin","oper","change","rx","unicast","multicast",
                                      "drop","bad","tx","tx_multi","tx_drop","tx_err")}
def monitor(index,ip,seconds,wait,tail,output,tx):
    host=ipaddress.ip_interface(ip)
    if host.with_prefixlen not in ("192.168.137.1/24","192.168.77.1/24"):
        raise ValueError("not a direct lab subnet")
    card=get(index)
    if card.kind!=6 or card.oper!=5 or card.speed!=1000000000:
        raise ValueError(values(card))
    identity=card.description,bytes(card.addr)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_BROADCAST,1)
        sock.setsockopt(socket.IPPROTO_IP,socket.IP_TTL,1)
        sock.bind((str(host.ip),0))
        dest=(str(host.network.broadcast_address),52011)
        with Path(output).open("x",encoding="utf-8") as f:
            def emit(row):
                print(json.dumps(row,separators=(",",":")),file=f,flush=True)
            emit(dict(start=dt.datetime.now().astimezone().isoformat(),port=index,ip=ip,scheduled=seconds,
                      wait=wait,tail=tail,tx_enabled=tx,card=card.description.decode("ascii","replace")))
            start=time.perf_counter()
            pos=0
            sent=0
            while True:
                elapsed=time.perf_counter()-start
                if elapsed>=seconds+wait+tail:break
                card=get(index)
                if card.kind!=6 or (card.description,bytes(card.addr))!=identity:raise RuntimeError("adapter changed")
                active=tx and wait<=elapsed<wait+seconds
                if active and pos%2==0 and card.oper==5 and card.speed==1000000000:
                    n=sock.sendto(struct.pack(">4sI",b"PG2T",sent),dest)
                    if n!=8:raise OSError("short heartbeat")
                    sent+=1
                row=dict(elapsed=round(elapsed,4),qpc=time.perf_counter(),active=active,sent=sent,**values(card))
                emit(row)
                if pos%20==0:print(row,flush=True)
                pos+=1
                time.sleep(.25)
            emit(dict(complete=True,sent=sent,elapsed=time.perf_counter()-start,**values(get(index))))
            print("COMPLETE",sent,flush=True)
if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("index",type=int)
    ap.add_argument("ip")
    ap.add_argument("output")
    ap.add_argument("--seconds",type=int,default=30)
    ap.add_argument("--wait",type=int,default=0)
    ap.add_argument("--tail",type=int,default=0)
    ap.add_argument("--isolated-probe",action="store_true")
    opt=ap.parse_args()
    if not 0<=opt.wait<=120 or not 0<=opt.tail<=120 or not 1<=opt.seconds<=900:ap.error("invalid duration")
    monitor(opt.index,opt.ip,opt.seconds,opt.wait,opt.tail,opt.output,opt.isolated_probe)
