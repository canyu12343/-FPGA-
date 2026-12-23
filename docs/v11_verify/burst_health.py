"""Measure complete E99 burst opportunities with a local receiver alone.
No browser, profile change, screen capture or external data transfer.
"""
import argparse
import os
import time


def test(seconds,kind,own_job=False):
    import psutil
    from dev_pixels import require,cv2,store,RESULTS,stamp,sha,Path
    from geometry_v11.quality import cloud_input as rx
    from geometry_v11.studio.stream import Rates
    import live_binding
    name=os.environ.get("PG200_TEST_IF")
    cv2.setNumThreads(1)
    def counters():
        x=psutil.net_io_counters(pernic=True,nowrap=False).get(name)
        require(x is not None,"select the wired interface")
        return (time.monotonic(),x.packets_recv,x.dropin,x.errin)
    require(5<=seconds<=360,"time")
    proof,geom,grid=live_binding.current()
    require(geom.wire.epoch==99,"board revision")
    state=Rates()
    history=[]
    samples=[]
    psutil.cpu_percent(interval=None)
    import multiprocessing as mp
    existing={item.pid for item in mp.active_children()}
    with rx.live(geom,grid,reader=kind) as stream:
        if own_job:
            # Only the single temporary receiver we just created. Never
            # edit other processes, affinities, devices or power policy.
            jobs=[item for item in mp.active_children() if item.pid not in existing]
            require(len(jobs)==1,"target")
            proc=psutil.Process(jobs[0].pid)
            require(proc.ppid()==os.getpid() and proc.nice()==psutil.NORMAL_PRIORITY_CLASS,"owner")
            proc.nice(psutil.ABOVE_NORMAL_PRIORITY_CLASS)
        begin=counters()
        last=t0=begin[0]
        while not stream.closed and time.monotonic()-t0<seconds:
            now=time.monotonic()
            if now-last>1.:
                last=now
                samples.append([float(psutil.cpu_percent(interval=None)),
                           int(psutil.virtual_memory().available/1048576)])
            data=stream.drain()[0]
            state.ingest(data)
            history.extend((r["frame_id"],r["seconds"]) for r in data)
            time.sleep(.034)
        end=counters()
        if own_job and proc.is_running():proc.nice(psutil.NORMAL_PRIORITY_CLASS)
    rows=stream.drain()[0]
    state.ingest(rows)
    history.extend((r["frame_id"],r["seconds"]) for r in rows)
    longest=good=streak=0
    windows=[]
    for pos,(k,t) in enumerate(history):
        streak=streak+1 if pos>0 and (k-history[pos-1][0])&0xffffffff==1 else 1
        longest=max(longest,streak)
        if streak>=8:
            windows.append(t-t0)
            good+=1
    per_second=[(v-u)/(end[0]-begin[0]) for v,u in zip(end[1:],begin[1:],strict=True)]
    report=state.report()
    values=dict(own_job=own_job,window_s=end[0]-begin[0],cc=kind,packet_hz=per_second,
                received=len(history),expected=report.get("expected"),hz=report.get("rx_hz"),
                longest=longest,opportunities=good,
                gap_s=max([b-a for a,b in zip([0.,*windows],[*windows,end[0]-t0])]),
                cpu=sum(v[0] for v in samples)/max(1,len(samples)),free=min(k[1] for k in samples),
                volumes=stream.details()["relay"],crc=stream.dec.counts.get("bad_crc",0))
    print("burst health",values,flush=True)
    path=RESULTS/("burst_health_"+stamp()+".json")
    print(path.name,store(path,dict(source=sha(Path(__file__)),session=values,windows=windows,
               status=report,reader=stream.details(),wire=dict(stream.dec.counts),
               captured_images=False,failure=stream.failure)),flush=True)
    require(not stream.failure and len(history)==stream.dec.validated>0,"no measurements")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--reader",choices=("direct","iocp","wide"),required=True)
    p.add_argument("--seconds",type=int,default=25)
    p.add_argument("--own-job",action="store_true",help="temporary child receiver above normal")
    a=p.parse_args()
    test(a.seconds,a.reader,a.own_job)
