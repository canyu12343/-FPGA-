"""Synthetic 30 Hz with a paper image of a box from seconds 6 to 10."""
from test_parcel_shot import setup,scene,shot,m,dash,threading,Path,subprocess,require
import time,json,tempfile
from geometry_v11 import field_window
from dev_pixels import WORK
from score_window import evaluate


class Clock:
    closed=False
    failure=""

    def __init__(self,ok,poster,window):
        self.start=time.perf_counter()
        self.ok,self.poster,self.window=ok,poster,window
        self.n=0
        self.frames=[]
        self.events=[]
        self.lock=threading.Lock()

    def advance(self,now):
        while self.start+self.n/30.<=now:
            j=self.n
            t=self.start+j/30.
            changed=self.window.busy and 6.<=t-self.window.started<10.
            sample=self.poster if changed else self.ok
            f=dict(sample,frame_id=j,seconds=t,certificate=dict(sample["certificate"],tick=j*900000))
            self.frames=(*self.frames[-7:],f)
            self.events.append(f)
            self.n+=1

    def read(self,t):
        with self.lock:
            self.advance(t)
            return 1,self.frames,30.,dict(complete=self.n)

    def drain(self):
        with self.lock:
            self.advance(time.perf_counter())
            batch,self.events=self.events,[]
            return batch,30.


def run(producer=True):
    pipe,build,_=setup()
    ok=pipe.rx.frames[-1]
    flat=build(scene(m.camera(pipe.geom),fill="poster"))
    with tempfile.TemporaryDirectory(dir=WORK) as td:
        folder=Path(td)
        (folder/"start.json").write_bytes(b"{}")
        trial=field_window.Window(folder)
        pipe.trial=trial
        pipe.rx=Clock(ok,flat,trial)
        pipe.parcel_solver=shot.Exposures(roof=True)
        pipe.stream_cartons=producer
        pipe.start()
        try:
            with dash.Server(pipe,0) as srv:
                require(srv.server_port!=18613,"isolated port")
                page,mime=srv.assets["/"]
                srv.assets["/"]=(page.replace(b"<body ",b'<body data-test="static" '),mime)
                t=threading.Thread(target=srv.serve_forever,daemon=True)
                t.start()
                try:
                    subprocess.run(["node",Path(__file__).with_name("check_carton_window.cjs"),
                                    srv.origin,"--synthetic"],check=True,timeout=68)
                finally:srv.shutdown();t.join(4)
        finally:pipe.close()
        record=json.loads(next(folder.glob("trial_*.json")).read_bytes())
        a=record["attempts"]
        result=record["report"]
        require(record["mode"]=="carton_live" and not record["verified_accuracy"] and
                result==field_window.summarize(record["frames"],a,"carton"),"meter mismatch")
        require({r["kind"] for r in a}=={"carton"} and len(a)==len({field_window.key(r) for r in a})==450,
                "duplicate or missing frames")
        require(not result["faults"] and 0<result["full"]<=330,"wrong count")
        require(any(v.get("box") and v.get("engine")=="native_roof" and v.get("roof_mode")=="direct" and
                    field_window.crease_proof(v.get("edges")) for v in a),"no optical evidence")
        require(any(v.get("eligible") and not v.get("box") for v in a),"no rejection recorded")
        require(not any(r.get("box") for r in a if 6.<=r["arrival"]-record["start"]<10.),
                "stale dimensions in flat segment")
        score=evaluate(record,500,[157.,83.,114.,610.])
        require(score["attempts"]==450 and score["models"]==result["full"],"missing denominator")
        print("PASS shared reads, explicit misses, no dimensions on paper, complete denominator",
              result["solvers"]["carton"])


if __name__=="__main__":
    import argparse
    cli=argparse.ArgumentParser()
    cli.add_argument("--poll",action="store_true")
    run(not cli.parse_args().poll)
