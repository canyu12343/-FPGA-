"""15-second software integration exercise. Repeated input. No camera, no accuracy scoring."""
from test_follow import inputs,ui,follow,threading,Path,subprocess,time,argparse,require,get
from dev_pixels import WORK
from geometry_v11 import table_native,field_window
from tempfile import TemporaryDirectory


class Clocked:
    closed=False
    failure=""
    def __init__(self,frames,interrupt):
        self.samples=frames
        self.interrupt=interrupt
        self.origin=time.perf_counter()
        self.index=0
        self.events=[]
        self.ring=[]
        self.lock=threading.Lock()

    def advance(self,now):
        tick=int(30.*(now-self.origin))
        for k in range(self.index,tick+1):
            t=self.origin+k/30.
            pick=0 if self.pipe.bench.back is None else 1
            if self.pipe.trial.busy and self.interrupt and t-self.pipe.trial.started>=6.:pick=8
            f=self.samples[pick]
            row=dict(f,seconds=t,frame_id=k,certificate=dict(f["certificate"],tick=899517*k))
            self.events.append(row)
            self.ring=(self.ring+[row])[-8:]
        self.index=max(self.index,tick+1)

    def read(self,now):
        with self.lock:
            self.advance(now)
            return 1,list(self.ring),30.,dict(complete=self.index)

    def drain(self):
        with self.lock:
            self.advance(time.perf_counter())
            prev,self.events=self.events,[]
            return prev,30.


def run(series,label,interrupt):
    require(table_native.attach(),"missing optical table")
    geom,frames,_=next(inputs(series,label))
    exercise(geom,frames,interrupt)


def exercise(geom,frames,interrupt,pool=None):
    with TemporaryDirectory(dir=WORK) as tmp:
        root=Path(tmp).resolve()
        (root/"start.json").write_text('{"generated":true}',encoding="ascii")
        window=field_window.Window(root)
        rx=Clocked(frames,interrupt)
        opts={} if pool is None else dict(pool=pool,compiled=True,complement=True)
        pipe=rx.pipe=ui.Pipeline(rx,geom,methods=("fast","rigid") if pool else (),trial=window,**opts)
        with ui.Server(pipe,0) as server:
            h,mime=server.assets["/"]
            h=h.replace(b"<body>",b'<body data-test="tracker">')
            h=h.replace("实测标定 · 尺寸精度待实物核验".encode(),"合成测试".encode())
            server.assets["/"]=(h,mime)
            server_thread=threading.Thread(target=server.serve_forever,daemon=True)
            server_thread.start()
            pipe.start()
            try:
                subprocess.run(["node",str(Path(__file__).with_name("check_bench_meter.cjs")),server.origin],
                          check=True,timeout=70)
            finally:
                pipe.close()
                server.shutdown()
            value=window.read()
            record=get(root/(value["name"]+".json"))
            assert record["mode"]=="fixed_refit"
            summary=value["summary"]
            print(summary,pipe.follow.counts)
            assert summary["n"]==450 and summary["gaps"]==0
            assert summary["solvers"]["refit"]["attempts"]==450
            assert all(v["kind"] in ("refit","fast") and (not v.get("box") or
                   (v["kind"]=="refit" and v["verified_cells"]>=4)) for v in record["attempts"])
            if pool:
                assert not pipe.errors and summary["solvers"]["fast"]["attempts"]>0
                assert not summary["solvers"]["fast"]["faults"]
            if interrupt:
                assert 120<=summary["full"]<=181 and summary["solvers"]["refit"]["not_attempted"]>=260
            else:
                assert summary["full"]==450 and not summary["faults"]
        print("PASS all 450 outcomes and sealed reference binding", "with loss" if interrupt else "stable")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    p.add_argument("--interrupt",action="store_true")
    a=p.parse_args()
    run(a.series,a.label,a.interrupt)
