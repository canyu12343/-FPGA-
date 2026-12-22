"""Calibrated depth challenge cases. No streaming or use of collected images."""
from types import SimpleNamespace
from test_parcel_kernel import np,cv2,metadata,scene,carton_now,native,require
from geometry_v11 import desk_contrast as vote,measure as m,table_native


def assert_set(desk,box,raw,positive):
    pixels=carton_now.decoded(raw.tobytes())
    try:p,s=vote.verify(box,pixels,desk)
    except m.NUMERIC as exc:
        require(not positive,str(exc))
        return "refused"
    require(positive and vote.validated(p,s),"unexpected positive")
    return p["basis"]


def run():
    cv2.setNumThreads(1)
    require(native.attach() and table_native.attach(),"missing kernels")
    meta=metadata()
    cam=meta["cam"]
    poses=0
    controls=0
    for i,opt in enumerate(({},{"center":-45.},{"yaw":-6.},{"pitch":20.},{"pitch":28.},
                     {"dist":720.,"dims":(217.,99.,125.)})):
        pitch=opt.get("pitch",24.)
        t=np.radians(pitch)
        table=(np.array([0.,-np.cos(t),-np.sin(t)]),310.,None,tuple(cam[k] for k in m.PARAMS))
        desk=SimpleNamespace(cam=cam,table=table,noise=.07)
        raw=scene(cam,**opt)
        box=native.analyze(meta,raw.tobytes(),5)["box"]
        flat=scene(cam,fill="poster",**opt)
        def test(a,positive=False):
            nonlocal controls
            if not positive:controls+=1
            return assert_set(desk,box,a,positive)
        require(test(raw,True)=="native","direct pass first")
        require(np.array_equal(flat["left"],raw["left"]) and np.array_equal(flat["right"],raw["right"]),
                "optical leak")
        test(flat)
        mask=raw["disp_q"]!=flat["disp_q"]
        h,w=mask.shape
        yy,xx=np.mgrid[:h,:w]
        rng=np.random.default_rng(581140+i)
        at=np.mean(box["left"],axis=0)
        for keep in (np.zeros_like(mask),abs(xx-at[0])<5.,(abs(yy-at[1])<6)&(abs(xx-at[0])<6)):
            low=flat.copy()
            low["disp_q"][keep]=raw["disp_q"][keep]
            test(low)
        for bit in (0,16,18,192,255):
            muted=raw.copy()
            muted["conf"]=bit
            test(muted)
        # A near-perfect but wrong surface, random disparity, and isolated
        # supporting values cannot replace a well distributed Q6 vote.
        for value in (-2.,2.,3.):
            shifted=raw.copy()
            shifted["disp_q"][mask]=np.clip(raw["disp_q"][mask].astype("i")+round(value*64),1,6143)
            test(shifted)
        noise=raw.copy()
        noise["disp_q"][mask]=rng.integers(1,6143,mask.sum(),dtype="u2")
        test(noise)
        wrong=raw.copy()
        wrong["disp_q"][mask]=np.clip(raw["disp_q"][mask].astype("i")+128,1,6143)
        block=rng.random((h//11+1,w//11+1))[yy//11,xx//11]>.65
        wrong["disp_q"][block]=raw["disp_q"][block]
        test(wrong)
        # Equivalent independent aperture corruption. About 60% of cells
        # are replaced by arbitrary codes, not a coherent competing plane.
        trial=raw.copy()
        trial["conf"][mask]=47
        trial["disp_q"][mask&~block]=noise["disp_q"][mask&~block]
        require(test(trial,True)=="contrast","spatial evidence not used")
        p,s=vote.verify(box,carton_now.decoded(trial.tobytes()),desk)
        for edit in (dict(native_pass=True),dict(span=[0,40]),dict(tests=[]),dict(cells=3)):
            require(not vote.validated(dict(p,**edit),s),"accepted invalid proof")
        # High-confidence support is selected by the sensor before fitting.
        confident=trial.copy()
        confident["conf"][mask&block]=239
        require(test(confident,True)=="textured","textured evidence not checked")
        poses+=1
    print("PASS",poses,"poses",controls,"controls")


if __name__=="__main__":run()
