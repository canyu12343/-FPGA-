"""Check every supported E99 queue terminates at the same strict decoder.

Uses the local, attested camera profile. Synthetic packets only. No socket.
"""
import ctypes as ct
import time
import zlib
import dev_pixels
from live_binding import current
from test_xyz_receiver import replace
from test_xyz_slots import Local, submit, sample, ring, check, sha


def test():
    _,geom,grid=current()
    packets,raw,points=sample(geom,120)
    follow,body,more=sample(geom,121)
    for reader in ("direct","wide","iocp"):
        ring.versions(reader)
        for fault in ("none","raw","xyz","incomplete","splice"):
            rx=ring.publisher(geom.wire,grid,sha(grid),reader)
            ram=(ct.c_ubyte*ring.LENGTH)()
            link=Local()
            rx.delivery=ring.Delivery(ram,link)
            view=ring.View(geom,ram)
            check(isinstance(rx.dec,ring.wire.Decoder) and
                  type(rx).accept is ring.wire.Source.accept and
                  type(rx).ingest is ring.old.Publish.ingest,"wrong E99 path")
            payload=packets.copy()
            if fault=="raw":payload[460]=replace(payload[460],157)
            if fault=="xyz":payload[300]=replace(payload[300],34)
            if fault=="incomplete":del payload[993]
            if fault=="splice":payload[1]=payload[1][:32]+follow[1][32:]
            submit(rx,payload,time.perf_counter()-.067)
            submit(rx,follow,time.perf_counter()-.032,step=223)
            expect=[(121,body,more)]
            if fault=="none":expect.insert(0,(120,raw,points))
            resets=0
            while link.data and link.data[0][0]=="reset":
                view.change(link.data.popleft()[1:])
                resets+=1
            check(bool(resets)==(fault!="none"),"generation not invalidated")
            check(len(link.data)==len(expect)==rx.dec.validated==rx.delivery.total,
                  reader+" "+fault+" did not reject/recover")
            for seq,pixels,p3 in expect:
                view.ingest_frame(link.data.popleft(),link)
                f=view.ring[-1]
                check(f["frame_id"]==seq and f["raw"]==pixels and f["xyz8"]==p3 and
                      f["xyz_crc"]==zlib.crc32(p3),"wrong pixel or XYZ8 pairing")
            rx.delivery.poll()
            check(not rx.delivery.pending,"slot not released")
        print(reader,"clean + 4 corruption or loss cases + recovery PASS",flush=True)
    for fn in (lambda:ring.versions("other"),lambda:ring.publisher(geom.wire,grid,sha(grid),"other")):
        try:fn()
        except ValueError:pass
        else:raise AssertionError("unknown queue accepted")


if __name__=="__main__":test()
