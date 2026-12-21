"""Exercise a real-time operator view with synthetic full-rate OSC9 pixel records.

Reissue only the sequence and timestamps for pacing. Reuse image bytes unmodified.
Never start a camera, decode a blind set, or use this test to score accuracy.
"""
import json,argparse,threading,subprocess
from pathlib import Path
from contextlib import nullcontext


def run(label,seconds,both,workers):
    from test_current_position import material,primary,require
    from geometry_v11 import table_native,area_worker
    from geometry_v10 import box_native_v10
    require(5<=seconds<=90 and primary.attach() and table_native.attach() and box_native_v10.attach(),"session")
    frames=[]
    for g in (2,8,20,23,35,36):
        geom,samples,ref=material("Burst1",g,label)
        for f,r in zip(samples[-4:],ref[-4:],strict=True):
            require(not r["out"]["front"].get("plane"),"face data")
            frames.append((f,r["out"]["full"]["surface"]["found"]))
    with (area_worker.Pool(geom,workers) if workers else nullcontext()) as pool:
        check(geom,frames,seconds,both,pool)


def check(geom,frames,seconds,both,pool):
    from test_refit_window import Clocked
    from test_current_position import ui,require,sha,np
    from dev_pixels import WORK,stamp,store
    from geometry_v11 import area_worker
    class Loop(Clocked):
        def advance(self,now):
            tick=int(30.*(now-self.origin))
            for k in range(self.index,tick+1):
                f=self.samples[k%len(self.samples)]
                row=dict(f,seconds=self.origin+k/30.,frame_id=k,certificate=dict(f["certificate"],tick=899517*k))
                self.events.append(row)
                self.ring=(self.ring+[row])[-8:]
            self.index=max(self.index,tick+1)

    rx=Loop([f for f,_ in frames],False)
    pipe=rx.pipe=ui.Pipeline(rx,geom,methods=("fast","rigid") if both else ("fast",),compiled=True,complement=True,pool=pool)
    out=WORK/("flow_"+stamp()+".json")
    with ui.Server(pipe,0) as server:
        html,mime=server.assets["/"]
        html=html.replace(b"<body>",b'<body data-test="flow">')
        html=html.replace("实测标定 · 尺寸精度待实物核验".encode(),"合成测试".encode())
        server.assets["/"]=(html,mime)
        worker=threading.Thread(target=server.serve_forever,daemon=True)
        worker.start()
        pipe.start()
        try:
            output=subprocess.check_output(["node",str(Path(__file__).with_name("check_area_flow.cjs")),
                       server.origin,str(seconds),"".join("1" if ok else "0" for _,ok in frames)],
                       encoding="utf8",timeout=seconds+45)
        finally:
            pipe.close()
            server.shutdown()
            worker.join(5)
    samples=json.loads(output)
    print("FLOW",samples)
    lat=np.percentile(pipe.latency,[50,95,100],axis=0).round(3).tolist()
    print(pipe.n,pipe.errors,dict(pipe.candidates),lat)
    print(out.name,store(out,dict(synthetic=True,schedule="repeated",n=pipe.n,faults=pipe.errors,
        workers=pool.count if pool else 0,methods=list(pipe.n),samples=samples,results=pipe.candidates,ms=lat,source={
            p.name:sha(p) for p in (Path(__file__),Path(ui.__file__),Path(area_worker.__file__),ui.HERE/"app.js",
            Path(__file__).with_name("check_area_flow.cjs"))})))
    require(not pipe.errors and samples["wrong"]==0 and samples["backwards"]==0,"wrong result")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("--seconds",type=int,default=10)
    p.add_argument("--both",action="store_true")
    p.add_argument("--workers",type=int,choices=(0,1,2),default=0)
    a=p.parse_args()
    run(a.label,a.seconds,a.both,a.workers)
