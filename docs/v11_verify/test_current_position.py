"""Proof-level integration and false-publication controls on scored synthetic fixtures."""
from position_trial import versions,folder,Path,get,store,np,require,sha,argparse,identity,noisy,primary,m,time,restore
from geometry_v11 import current_position as pos,dashboard as ui
from collections import Counter
import subprocess,threading


def material(series,g,label):
    require(series.startswith(("Burst","Range")) and label.isalnum() and primary.attach(),"fixture")
    root=folder(series)
    src=root/("locate_"+label+".json")
    saved=get(src)
    loc=root/("group_%02d"%g)
    desc=loc/"summary.json"
    row=saved["records"][g]
    a=get(desc)
    require(saved["source"]==versions() and saved["synthetic"] and row["source"]==sha(desc),"source")
    _,_,geom,_,_,proof=(identity if series.startswith("Range") else noisy)(a["inputs"]["key"])
    require(proof["generated_in_memory"] and not proof["physically_captured"] and proof==a["inputs"],"input")
    return geom,[restore(loc,r,geom) for r in a["frames"]],row["records"]


class Receiver:
    closed=False
    failure=""
    def __init__(self,frame):
        self.frame=frame
    def read(self,now):
        # Expose exactly one immutable validation exposure to the operator.
        return 1,[dict(self.frame,seconds=now-.003)],30.,dict(complete=1)


def verify(series,label):
    ctr=Counter()
    for g in range(8):
        geom,frames,ref=material(series,g,label)
        ctrl=ui.Pipeline(Receiver(frames[0]),geom,methods=(),compiled=True,complement=True)
        for f,r in zip(frames,ref,strict=True):
            f=dict(f,seconds=time.perf_counter())
            actual=ctrl.review(1,f,"fast")
            expected=r["out"]["front"]
            kind="native"
            if not expected.get("plane") and r["out"]["full"]["surface"]["found"]:
                expected=r["out"]["full"]
                kind="desk"
            require(not actual["box"] and actual["surface"]==expected["surface"] and
                    actual["kernel"]==kind and m.identity(f)==actual["frame"],"position mismatch")
            now=time.perf_counter()
            record=(1,f,actual,ui.scene(f))
            meta=dict(source="live",dim=False,loc_error=False,loc_ok=True,frame=m.identity(f))
            ctr[kind if actual["surface"]["found"] else "abstained"]+=1
            require(pos.exact(meta,record,f)==(kind=="desk"),"frame binding")
            for option in (dict(source="rigid"),dict(dim=True),dict(loc_error=True),dict(loc_ok=False),
                           dict(frame=dict(meta["frame"],crc=f["crc32"]^1))):
                require(not pos.exact(dict(meta,**option),record,f),"incorrect exact flag")
            require(not pos.exact(meta,record,dict(f)) and not ui.eligible(record,f,2,now) and
                    not ui.eligible(record,f,1,now+2.),"reused previous exposure")
            ctrl.rx.frame=f
            ctrl.last["fast"]=record
            view,raw=ctrl.get(kind="fast")
            if view["available"]:require(view["key"]==ui.tag(f) and raw is f["raw"],"unmatched snapshot")
            if g==0:
                fail=pos.locate(dict(f,certificate=dict(f["certificate"],loc_error=True)),geom,True)
                require(fail["reason"]=="locator_error" and not fail["surface"]["found"],"hard veto")
                try:pos.locate(dict(f,crc32=0 if f["crc32"] else 1),geom,True)
                except ValueError:pass
                else:raise AssertionError("bypassed CRC")
        if g==0:print("PASS eligibility, changed generation, control error and CRC")
    require(ctr["desk"]>0 and ctr["native"]>0 and ctr["abstained"]>0,"did not exercise each path")
    print("PASS integrated",ctr)


class FixedRx(Receiver):
    def read(self,now):
        # Preserve one attached sample. The test has no live data,
        # transport or clock claim. Pin its arrival while checking UI.
        self.frame["seconds"]=now-.004
        return 1,[self.frame],30.,dict(complete=1)


def browser(series,label):
    geom,frames,ref=material(series,1,label)
    r=ref[4]
    f=dict(frames[4],seconds=time.perf_counter())
    rx=FixedRx(f)
    ctrl=ui.Pipeline(rx,geom,methods=(),compiled=True,complement=True)
    v=ctrl.review(1,f,"fast")
    require(v["kernel"]=="desk" and v["surface"]==r["out"]["full"]["surface"],"missing area")
    v["host_ms"]=v["ms"]
    ctrl.last["fast"]=(1,f,v,ui.scene(f))
    with ui.Server(ctrl,0) as server:
        html,mime=server.assets["/"]
        html=html.replace(b"<body>",b'<body data-test="area">')
        html=html.replace("实测标定 · 尺寸精度待实物核验".encode(),"合成测试".encode())
        server.assets["/"]=(html,mime)
        t=threading.Thread(target=server.serve_forever,daemon=True)
        t.start()
        try:subprocess.run(["node",Path(__file__).with_name("check_position.cjs"),server.origin],timeout=50,check=True)
        finally:server.shutdown();t.join(4)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("--browser",action="store_true")
    a=p.parse_args()
    if a.browser:browser("Burst1",a.label)
    else:verify("Range1",a.label)
