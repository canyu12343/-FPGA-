"""Physical counterexamples for desk-vs-solid decisions. No real captures."""
from test_parcel_kernel import np,cv2,metadata,scene,carton_now,native,require
from geometry_v11 import solid_wall as wall,measure as m


def run():
    cv2.setNumThreads(1)
    require(native.attach(),"build parcel kernel")
    meta=metadata()
    cam=meta["cam"]
    def support(p):
        t=np.radians(p)
        return np.array([0.,-np.cos(t),-np.sin(t)]),310.,None,tuple(cam[k] for k in m.PARAMS)
    def inspect(raw,box,pitch,expected):
        data=carton_now.decoded(raw.tobytes())
        try:v=wall.certify(box,data,support(pitch),.07)
        except ValueError as exc:
            require(not expected,str(exc))
            return
        require(expected and v["kind"] in ("point","wall","patches"),"accepted flat or corrupted input")
    for opt in ({},{"center":-45.},{"yaw":-6.},{"pitch":20.},{"pitch":28.},
                {"dist":720.,"dims":(217.,99.,125.)}):
        pitch=opt.get("pitch",24.)
        raw=scene(cam,**opt)
        model=native.analyze(meta,raw.tobytes(),5)["box"]
        flat=scene(cam,fill="poster",**opt)
        require(np.array_equal(flat["left"],raw["left"]) and
                np.array_equal(flat["right"],raw["right"]),"unexpected optical clue")
        inspect(raw,model,pitch,True)
        stats=wall.side(model,carton_now.decoded(raw.tobytes()),support(pitch),.07)
        require(wall.accept(stats) and wall.spread(stats),"visible wall support")
        inspect(flat,model,pitch,False)
        no=raw.copy()
        no["conf"]=0
        inspect(no,model,pitch,False)
        uv=np.rint(np.array(model["left"])[:4].mean(0)).astype(int)
        y,x=np.ogrid[:480,:640]
        # A single correlated 11x11 speckle can cover several block labels.
        spot=flat.copy()
        fake=(abs(x-uv[0])<=5)&(abs(y-uv[1])<=5)
        spot["disp_q"][fake]=raw["disp_q"][fake]
        inspect(spot,model,pitch,False)
        line=flat.copy()
        fake=abs(y-uv[1])<=2
        line["disp_q"][:]=np.where(fake,raw["disp_q"],flat["disp_q"])
        inspect(line,model,pitch,False)
        # A common 1/8 pixel subpixel offset cannot establish the object.
        shift=flat.copy()
        ok=shift["disp_q"]<6120
        shift["disp_q"][ok]+=8
        inspect(shift,model,pitch,False)
    print("PASS 6 analytic solids, identical optical posters, empty confidence, one bad patch, stripes and drift")


if __name__=="__main__":run()
