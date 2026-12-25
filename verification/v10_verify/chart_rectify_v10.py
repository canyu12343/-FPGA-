"""Predict a row map on a different chart before generating the test exposure.

This is a synthetic dev-only experiment. Inputs consist solely of the two
analytic images in chart_test_v10. The CAD model sees 8-bit images, never
true disparity, fitted parameters, object masks, or test-set size labels.
"""
import chart_test_v10 as fixture
from chart_test_v10 import (SITES,verify,need,pair,execute,report,store,ROOT,sha,digest,Path,
                            stamp,OUT,np,sys)
from geometry_v10 import vertical_fit as optical
from collections import Counter

def run(sim,seed):
    need(seed in (41,42,43),"development fixture only")
    d,p=verify(sim)
    fits={}
    for k,s in SITES.items():
        fits[k]=optical.inspect(*pair(seed+50,**s))
    need(all(not fits[k]["fit_allowed"] for k in ("clean","unrelated","flat","repeat")),
         "negative control")
    predicted=OUT/("row_model_"+str(seed)+"_"+stamp()+".json")
    stamp_fit=store(predicted,dict(driver=sha(Path(__file__)),optical=sha(Path(optical.__file__)),
                   fixture=sha(Path(fixture.__file__)),fit_seed=seed+50,score_seed=seed,fits=fits,synthetic=True))
    print(predicted.name,stamp_fit,flush=True)
    for k,v in fits.items():print(k,v["reason"],v.get("held_abs"),flush=True)
    payload=[]
    images=[]
    for k,s in SITES.items():
        a,b=pair(seed,**s)
        if fits[k]["fit_allowed"]:
            b,valid=optical.chart_inverse(b,fits[k]["coefficients"])
            need(valid[12:-12,12:-12].all(),"border")
        payload.append(np.stack([a,b],axis=2).tobytes())
        images.append((a,b))
    outputs=execute(sim,payload)
    need(stamp_fit==sha(predicted),"prediction changed")
    rows=report(outputs,images,payload)
    test=OUT/("chart_"+str(seed)+"_vertical_"+stamp()+".json")
    obj=dict(simulator=sim,manifest=sha(d/"manifest.json"),binary=sha(p),driver=sha(Path(__file__)),
           coverage_source=sha(ROOT/"software/host_pc/geometry_v10/stream_dashboard.py"),
           confidence=sha(ROOT/"software/host_pc/udp_contest_v9.py"),desk=False,synthetic=True,
           parameters=SITES,seed=seed,blur=False,opencv=fixture.cv2.__version__,numpy=np.__version__,
           prediction=predicted.name,prediction_hash=stamp_fit,cases=rows)
    print(test.name,store(test,obj),flush=True)
    for k,r in rows.items():
        print(k,r["flags"],[r["stats"][n]["interior"].get("ok1_pct") for n in ("reliable","overlay")])
if __name__=="__main__":run(sys.argv[1],int(sys.argv[2]))
