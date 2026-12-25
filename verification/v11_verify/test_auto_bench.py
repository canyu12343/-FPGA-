"""Live server contract and station trials on repeat exposures, without a camera or capture."""
import threading,subprocess,argparse
from tempfile import TemporaryDirectory
from entry_predict import (acquire,restore,get,require,native,table_native,Path,time,m,cv2)
from dev_pixels import WORK
from geometry_v11 import dashboard as ui,field_window,face_native,radiometry,bench_monitor
from test_refit_window import Clocked


class Conveyor(Clocked):
    """Repeat actual synthetic pixel planes at 30 Hz for UI and lifecycle tests."""
    def advance(self,now):
        tick=int(30.*(now-self.origin))
        for k in range(self.index,tick+1):
            t=self.origin+k/30.
            state=self.pipe.auto_desk.phase
            pick=0 if state!="on" else 1
            if self.pipe.trial.busy:
                if t>=self.pipe.trial.started+5.:pick=2
                if t>=self.pipe.trial.started+10.:pick=3
            f=self.samples[pick]
            row=dict(f,seconds=t,frame_id=k,certificate=dict(f["certificate"],tick=899517*k))
            self.events.append(row)
            self.ring=(self.ring+[row])[-8:]
        self.index=max(self.index,tick+1)


def examples():
    root,geom,proof=acquire("Range1")
    folder=root/"group_00"
    meta=get(folder/"summary.json")
    require(proof==meta["inputs"] and not proof["physically_captured"],"synthetic only")
    frames=[restore(folder,meta["frames"][i],geom) for i in (0,1,0,2)]
    return geom,frames


def transitions(geom,frames):
    from types import SimpleNamespace
    class Capture:
        closed=False
        def read(self,now):
            v=self.f
            samples=[dict(v,seconds=now-(8-i)/30,frame_id=i,
                 certificate=dict(v["certificate"],tick=i*899517)) for i in range(1,9)]
            return 1,samples,30.,{}
    rx=Capture()
    def latest():
        g,s,h,c=rx.read(time.perf_counter())
        return g,s[-1],h,c
    pipe=SimpleNamespace(compiled=True,n={"rigid":0},rx=rx,geom=geom,stop=threading.Event(),
             latest=latest,follow=SimpleNamespace(active=lambda:False))
    auto=bench_monitor.Monitor(pipe)
    rx.f=frames[1]
    a=auto.begin()
    require(not a["ok"] and not auto.engaged(),"loaded desk admitted")
    rx.f=frames[0]
    require(auto.begin()["ok"] and not auto.begin()["ok"],"double capture")
    before=auto.state()
    cur=auto.review(1,latest()[1])
    require(auto.state()["phase"]=="on" and not cur["box"],"same image counted")
    def at(index,sample):return dict(sample,frame_id=index,certificate=dict(sample["certificate"],tick=index*899517))
    fresh=at(12,frames[1])
    result=auto.review(1,fresh)
    require(auto.accepts(result) and result["box"] and result["frame"]==m.identity(fresh),"wrong exposure")
    require(bench_monitor.confirmed(result["solid"]) and not bench_monitor.confirmed(None) and
            not bench_monitor.confirmed(dict(kind="point",wins=100,cells=0)),"solid evidence")
    capture=(1,fresh,result,ui.scene(fresh))
    fresh["seconds"]=time.perf_counter()
    gone=dict(at(13,frames[0]),seconds=fresh["seconds"])
    require(not ui.eligible(capture,gone,1,time.perf_counter()),"ghost box")
    changed=auto.review(2,at(14,frames[1]))
    require(auto.state()["phase"]=="blocked" and auto.desk is None and not auto.accepts(result) and
            not changed["box"],"stale box")
    auto.end()
    require(auto.begin()["ok"] and not auto.accepts(result),"reference reuse")
    auto.until=time.perf_counter()-.01
    require(auto.state()["phase"]=="blocked" and auto.desk is None,"no expiry")
    auto.end()
    require(auto.state()["phase"]=="off" and not auto.accepts(result) and before["revision"]<auto.version,
        "returned old version")
    print("PASS blank refusal, no duplicate, changed target, generation, withdrawal, reset and expiry")


def browser(geom,frames,verified=False):
    with TemporaryDirectory(dir=WORK) as tmp:
        folder=Path(tmp).resolve()
        (folder/"start.json").write_text('{"generated":true}',encoding="ascii")
        window=field_window.Window(folder)
        rx=Conveyor(frames,False)
        pipe=rx.pipe=ui.Pipeline(rx,geom,compiled=True,trial=window,verified_desk=verified)
        with ui.Server(pipe,0) as server:
            h,mime=server.assets["/"]
            h=h.replace(b"<body>",b'<body data-test="bench-loop" data-confirmed="'+(b"1" if verified else b"0")+b'">')
            h=h.replace("实测标定 · 尺寸精度待实物核验".encode(),"合成测试".encode())
            server.assets["/"]=(h,mime)
            st=threading.Thread(target=server.serve_forever,daemon=True)
            st.start()
            pipe.start()
            try:
                subprocess.run(["node",Path(__file__).with_name("check_auto_bench.cjs"),server.origin],
                               check=True,timeout=105)
            finally:
                pipe.close()
                server.shutdown()
        info=window.read()
        doc=get(folder/(info["name"]+".json"))
        require(not info["summary"]["faults"] and info["desk"] and doc["mode"]=="fixed_desk" and
             len(doc["frames"]) in (449,450,451),"ledger")
        groups=[[],[],[]]
        for a in doc["attempts"]:
            if a["kind"]!="rigid" or not a.get("eligible"):continue
            require(a["empty"]==doc["reference"]["empty"] and a["desk_revision"]==doc["reference"]["revision"],
                    "changed background")
            if a.get("box"):
                if verified:
                    from geometry_v11 import bench_record
                    require(bench_record.valid(a),"unverified independent acquisition")
                    fake=dict(a,associated_frame=a["frame"])
                    require(not bench_record.valid(fake),"self confirmation")
                else:
                    require(a.get("fit")=="outline" and a["verified_cells"]>=4 and
                            bench_monitor.confirmed(a.get("solid")),"no proof")
                groups[int((a["arrival"]-doc["start"])//5.)].append(a)
        counts=[len(a) for a in groups]
        require(counts[0]>0 and counts[2]>0 and counts[1]==0,"stale after removal")
        print("PASS queued removal and second placement",counts,info["summary"]["solvers"]["rigid"])


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--browser",action="store_true")
    p.add_argument("--verified",action="store_true")
    args=p.parse_args()
    cv2.setNumThreads(1)
    require(native.attach() and table_native.attach() and face_native.attach() and radiometry.attach(),"kernels")
    ctx=examples()
    transitions(*ctx)
    if args.browser:browser(*ctx,verified=args.verified)
