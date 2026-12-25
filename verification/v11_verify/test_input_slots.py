"""Same OSC9 pixels as the end-to-end RTL regression. Do not open a socket."""
import argparse,time,ctypes as ct


def run(label):
    from test_current_position import material,require,np
    from geometry_v11 import isolated_input as iso
    geom,frames,_=material("Range1",0,label)
    # Synthetic restoration does not include the on-wire integral line offset.
    # Add it solely for the metadata ABI. It is not read by the detector.
    frames=[dict(f,dline=int(round(f["certificate"]["skew_lines"]))) for f in frames]
    ctx=iso.get_context("spawn")
    memory=ctx.RawArray("B",iso.NSLOT*iso.SIZE)
    read,write=ctx.Pipe()
    feed=iso.Delivery(memory,write)
    view=iso.View(geom,memory)
    now=time.perf_counter()
    # Fill every slot, then withhold all acknowledgements for one exposure.
    for i in range(9):
        feed.next(2,dict(frames[i],seconds=now-.175+i*.024),{"complete":i+1})
    require(feed.peak==8 and feed.relay_loss==1 and not feed.free,"bounded writer")
    for i in range(8):
        msg=read.recv()
        require(msg[0]=="frame","expected frame")
        view.ingest_frame(msg,read)
        require(view.ring and view.ring[-1]["raw"]==frames[i]["raw"] and
                view.ring[-1]["crc32"]==frames[i]["crc32"],"slot contents")
        geom.identity(view.ring[-1])
    require(not read.poll() and not np.ctypeslib.as_array(memory).any(),"residual image")
    before=view.gen
    feed.poll()
    feed.next(2,dict(frames[9],seconds=time.perf_counter()),{"complete":10})
    view.ingest_frame(read.recv(),read)
    require(view.gen>before and len(view.ring)==1 and len(view.drain()[0])==9,"gap")
    feed.next(3,dict(frames[0],seconds=time.perf_counter()-1),{"complete":11})
    view.ingest_frame(read.recv(),read)
    require(not view.ring and view.slow==1,"stale")
    feed.next(4,dict(frames[1],seconds=time.perf_counter()),{"complete":12})
    msg=read.recv()
    view.ingest_frame(msg,read)
    require(len(view.ring)==1,"restore")
    try:view.ingest_frame(msg,read)
    except ValueError:pass
    else:raise AssertionError("duplicate descriptor")
    # A packet-level rejection signals a new epoch before its first frame.
    # That first frame must not be linked to the predecessor in the old epoch.
    feed.invalidate(5)
    kind,g,s=read.recv()
    require(kind=="reset","expected epoch notice")
    with view.lock:view.change((g,s))
    require(not view.ring and view.previous is None,"stale continuity after explicit reset")
    feed.next(5,dict(frames[6],seconds=time.perf_counter(),generation=3),{"complete":13})
    view.ingest_frame(read.recv(),read)
    require(len(view.ring)==1 and view.previous["generation"]==3,"new epoch")
    feed.next(5,dict(frames[8],seconds=time.perf_counter(),generation=3),{"complete":14})
    try:view.ingest_frame(read.recv(),read)
    except ValueError as exc:require("sequence" in str(exc),"other error")
    else:raise AssertionError("silent gap inside one epoch")
    # Use a fresh ordered receiver after the deliberate fatal protocol violation.
    read.close()
    write.close()
    read,write=ctx.Pipe()
    feed=iso.Delivery(memory,write)
    view=iso.View(geom,memory)
    feed.next(5,dict(frames[7],seconds=time.perf_counter(),generation=3),{"complete":1})
    msg=read.recv()
    memory[msg[3]*iso.SIZE]^=2
    try:view.ingest_frame(msg,read)
    except ValueError:pass
    else:raise AssertionError("tampered pixels accepted")
    require(not np.ctypeslib.as_array(memory).any(),"slot not cleared")
    read.send((3,0))
    try:feed.poll()
    except ValueError:pass
    else:raise AssertionError("stale release")
    read.close()
    write.close()
    print("PASS byte parity, full bridge, invalidation, stale frame, recovery, duplicate, CRC, stale release, zeroing")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    run(p.parse_args().label)
