"""Train fixture only. Faults must not turn a disagreement into a measurement."""
import copy
from development_witness import STAGE,STAGE_ID,sha,json,manifests,inputs,cv2,np
from contour_crosscheck_v9 import crosscheck,step_center,ndtr
from temporal_v7 import measurement_gate


def check():
    t=np.linspace(-4,4,101)
    for amp in (-70,70):
        x=step_center(t,100+amp*ndtr((t-.43)/.8)+3*t)
        assert x and abs(x[0]-.43)<.02 and x[1]*amp>0,x
    assert step_center(t,t*5+10) is None
    item=manifests()["near_vga"][1][0]
    left,right,q,c=inputs("near_vga",0,item)
    manifest=STAGE/"manifest.json"
    assert sha(manifest)==STAGE_ID
    p=STAGE/(item["sha256"]+".json")
    assert json.loads(manifest.read_bytes())[item["sha256"]]==sha(p)
    model=json.loads(p.read_bytes())
    before=copy.deepcopy(model)
    for im in (left,right,q,c):im.setflags(write=False)
    def evaluate(l=left,r=right,codes=q,flags=c,m=model):
        record=crosscheck((l,r),codes,flags,item["cam"],m)
        assert not (set(record)&{"valid","publishable","L_mm","W_mm","H_mm"})
        return record
    ok=evaluate()
    assert ok["confirmed"] and ok["raw_iou"]>.75,ok
    for fault in (dict(codes=np.full_like(q,65535)),dict(flags=np.zeros_like(c)),dict(r=right[:-2]),
                  dict(l=left*0),dict(r=right*0),dict(r=np.roll(right,5,axis=0)),
                  dict(r=np.roll(right,6,axis=1)),dict(r=left),dict(l=right,r=left),
                  dict(m=dict(model,plane_d=0.)),dict(m=dict(model,plane_n=[1.,0.,0.])),
                  dict(m=dict(model,yaw_rad=float("nan"))),dict(m=dict(model,H_mm=model["H_mm"]*1.25))):
        rejected=evaluate(**fault)
        assert not rejected["confirmed"],(fault.keys(),rejected)
    for extra in (dict(veto=["geometry","uncertainty"]),dict(condition=600),dict(paired=2),
                  dict(converged=False),dict(p80_px=.55),dict(support=.60),dict(silhouette_iou=.8)):
        result=evaluate(m=dict(model,fit=dict(model["fit"],**extra)))
        assert not result["eligible"] and not result["confirmed"]
    assert model==before and not measurement_gate(model,q.shape)["valid"] and not model["publishable"]
    print("PASS raw eyes, Q6, height, rejected evidence, unchanged station gate")


if __name__=="__main__":
    cv2.setNumThreads(1)
    check()
