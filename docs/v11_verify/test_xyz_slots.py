"""Verify ownership under pressure, faults, stale acknowledgments and reordering."""
from collections import deque
import ctypes as c
import time
import zlib
from test_xyz_receiver import sample,submit,check,sha,verify,argparse,address
from geometry_v11.quality import cloud_input as ring


class Local:
    def __init__(self):
        self.data=deque()
        self.ack=deque()
    def send(self,msg):
        if type(msg[0])==int:self.ack.append(msg)
        else:self.data.append(msg)
    def poll(self):return bool(self.ack)
    def recv(self):return self.ack.popleft()


def source(geom,grid):
    ram=(c.c_ubyte*ring.LENGTH)()
    link=Local()
    rx=ring.Publisher(geom.wire,grid,sha(grid))
    rx.delivery=ring.Delivery(ram,link)
    view=ring.View(geom,ram)
    return rx,ram,view,link


def run(run):
    _,geom,grid=verify(run,*address())
    packets,raw,cloud=sample(geom,120)
    for bad in (-1,0,9,17,22,ring.TAG.size+415):
        rx,ram,view,link=source(geom,grid)
        submit(rx,packets,time.perf_counter()-.032)
        check(len(link.data)==1 and rx.dec.validated==rx.delivery.total==1,"no slot")
        msg=link.data.popleft()
        slot=msg[3]
        ptr=ring.address(ram,slot)
        if bad>=0:c.c_ubyte.from_address(ptr+bad).value^=4
        try:
            view.ingest_frame(msg,link)
        except ValueError as exc:
            check(bad>=0 and not view.ring and "XYZ8" in str(exc),"fault not rejected")
        else:
            check(bad<0 and len(view.ring)==1,"unexpected success")
            f=view.ring[-1]
            check(f["raw"]==raw and f["xyz8"]==cloud and f["xyz_crc"]==zlib.crc32(cloud),"wrong data")
        check(not any(c.string_at(ptr,ring.TAG.size+ring.SIZE)),"side data survived")
        rx.delivery.poll()
        check(not rx.delivery.pending,"acknowledgment")
    rx,ram,view,link=source(geom,grid)
    submit(rx,packets,time.perf_counter()-.032)
    f=rx.ring[-1]
    for _ in range(12):rx.delivery.next(0,f,{})
    check(rx.delivery.total==13 and rx.delivery.peak==8 and rx.delivery.relay_loss==5
          and len(link.data)==8,"exhaustion")
    msgs=list(link.data)
    for m in reversed(msgs):link.send((m[3],m[4]))
    rx.delivery.poll()
    check(not rx.delivery.pending,"order")
    link.send((msgs[0][3],msgs[0][4]))
    try:rx.delivery.poll()
    except ValueError:pass
    else:raise AssertionError("duplicate acknowledgment")
    print("PASS paired relay, corrupt slot and payload, eight pending, five skipped, reordered and stale ACK")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run")
    run(p.parse_args().run)
