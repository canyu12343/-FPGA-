"""Single in-flight locator and exact display ownership. No camera, frame replay or clock sleeps."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from surface_stream_v9 import SurfaceLane
from contest_record_v9 import sample_id
from contest_station_v9 import LiveSurface
from udp_contest_v9 import Profile
from types import SimpleNamespace
from unittest.mock import patch
from concurrent.futures import Future


def frame(k,seconds,gen=9):
    stamp=dict(tick=k*900000,line_l=1140,line_r=1141,dt_cyc=4,commit_ms=31.5)
    return dict(generation=gen,calib_id=81,cfg_epoch=4,crc32=3*k+37,width=640,height=480,dline=0,
                frame_id=k,seconds=seconds,certificate=stamp,flags=profile.flags|1,frac=6)


profile=Profile(640,480,81,4,False)


class Pool:
    def __init__(self):self.queue=[]
    def submit(self,fn,f):
        task=Future()
        assert not self.queue
        self.queue.append((task,f))
        return task
    def finish(self):
        job,f=self.queue.pop()
        job.set_result(dict(kind="visible_surface",found=True,evidence="stub",kernel="reference",ms=2.,test=f["crc32"]))


def fail(fn):
    try:fn()
    except ValueError:return
    raise AssertionError("expected failure")


def run():
    emitted=[]
    ack=[]
    sink=SimpleNamespace(action=emitted.append)
    sig=SimpleNamespace(profile=profile,check=lambda:None)
    live=LiveSurface(sig,sink,SimpleNamespace(submit=lambda f,t:ack.append((sample_id(f),t))))
    pool=Pool()
    s=SurfaceLane(pool,live)
    t=SimpleNamespace(perf_counter=lambda:now)
    with patch("surface_stream_v9.time",t),patch("contest_station_v9.time",t):
        a,b,c,d,e=[frame(i,1.+i/30.) for i in range(5)]
        now=1.0001
        assert s.poll(72,[a])==((a,),None)
        for i in range(4):assert s.poll(72,[a])==((a,),None)
        assert len(pool.queue)==1
        now=1.034
        assert s.poll(72,[a,b])==((a,),None)
        pool.finish()
        shown,r=s.poll(72,[a,b])
        assert shown[-1] is a and r["frame_key"]==sample_id(a) and len(ack)==len(emitted)==1
        assert s.poll(72,[a,b])==(shown,r)
        now=1.070
        assert s.poll(72,[a,b,c])==(shown,r)
        now=1.088
        assert s.poll(72,[a,b,c])==((a,b,c),None)
        pool.finish()
        assert s.poll(72,[a,b,c])==((a,b,c),None)  # No rewind to b.
        assert emitted[-1]["test"]==b["crc32"] and ack[-1][0]==sample_id(b)
        assert s.poll(72,())==((),None)
        pool.finish()
        now=1.101
        assert s.poll(72,[d])==((d,),None)
        assert s.discarded==1 and len(emitted)==2
        now=1.134
        assert s.poll(73,[e])==((e,),None)
        pool.finish()
        assert s.poll(73,[e])==((e,),None)
        assert s.discarded==2 and len(emitted)==2
        assert len(pool.queue)==1
        pool.finish()
        now=1.455
        fresh=frame(9,1.45)
        assert s.poll(73,[fresh])==((fresh,),None)
        assert len(emitted)==3 and emitted[-1]["reason"]=="stale" and len(ack)==2
        now=1.47
        pool.finish()
        show,last=s.poll(73,[fresh],closing=True)
        assert show[-1] is fresh and last["frame_key"]==sample_id(fresh)
        assert len(emitted)==4 and len(ack)==3 and s.submitted==s.retired+s.discarded
        assert not s.inflight and not pool.queue
        fail(lambda:s.poll(73,[fresh,frame(11,1.48,10)]))
        fail(lambda:live.key_for(73,dict(fresh,dline=4)))
        fail(lambda:live.key_for(73,dict(fresh,certificate=dict(fresh["certificate"],line_r=1111))))
        fail(lambda:live.key_for(73,dict(fresh,calib_id=0)))
        # An uncalibrated profile never sends an image to the geometric solver.
        lane=SurfaceLane(pool,LiveSurface(None,sink))
        assert lane.poll(71,[fresh])==([fresh],None) and not pool.queue
    print("PASS latest-only display, dropped work on timeout and restart, no wrong-generation UART commit")


if __name__=="__main__":run()
