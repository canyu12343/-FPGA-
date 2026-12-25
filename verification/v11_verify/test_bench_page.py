"""Purely synthetic integration. Each analytic frame repeats eight times for UI continuity.

Repetition exercises the operator workflow only. It cannot establish
noise reduction, true motion handling, or accuracy on a real table.
"""
from range_predict import get,folder,identity,restore,require
from geometry_v11 import dashboard as dash, fixed_session
from dev_pixels import Path,np
import subprocess,threading,argparse


class ThreePoses:
    failure=""
    closed=False
    def __init__(self,frames):
        self.frames=frames
        self.index=0

    def read(self,now):
        p=self.pipe.bench
        if p.back is not None:self.index=max(self.index,1)
        if p.initial is not None:self.index=2
        f=self.frames[self.index]
        last=108+100*self.index
        return 1,[dict(f,seconds=now-(last-i)*.0333,frame_id=i,
                      certificate=dict(f["certificate"],tick=899517*i)) for i in range(last-7,last+1)],30.,{"complete":24}


def run(tag,pending=False):
    root=folder(tag)/("group_04" if pending else "group_00")
    v=get(root/"summary.json")
    _,_,geom,_,_,proof=identity(v["inputs"]["key"])
    require(v["inputs"]==proof and proof["generated_in_memory"] and not proof["physically_captured"],"source")
    offset=3 if pending else 0
    frames=[restore(root,r,geom) for r in v["frames"][offset:offset+3]]
    rx=ThreePoses(frames)
    rx.pipe=dash.Pipeline(rx,geom)
    with dash.Server(rx.pipe,0) as server:
        html,mime=server.assets["/"]
        html=html.replace(b"<body>",b'<body data-test="tripod">')
        html=html.replace("实测标定 · 尺寸精度待实物核验".encode(),"合成测试".encode())
        server.assets["/"]=(html,mime)
        t=threading.Thread(target=server.serve_forever,daemon=True)
        t.start()
        try:
            subprocess.run(["node",Path(__file__).with_name("check_bench.cjs"),server.origin,"pending" if pending else "regular"],timeout=90,check=True)
            require(rx.pipe.bench.initial is None and rx.pipe.bench.back is None,"expired captures")
        finally:server.shutdown()

if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("generated")
    cli.add_argument("--pending",action="store_true")
    a=cli.parse_args()
    run(a.generated,a.pending)
