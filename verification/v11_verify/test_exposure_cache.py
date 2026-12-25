"""Confirm the ROI optimization and exact-sharing contract without real images."""
import copy
from test_parcel_shot import setup,shot,m,np,require
from geometry_v11 import burst,fixed_session
from udp_contest_v9 import reliable


def run():
    pipe,_,_=setup()
    frames=pipe.rx.frames
    cam=m.camera(pipe.geom)
    gen=pipe.rx.gen
    stamp=[20.]
    api=shot.Exposures(clock=lambda:stamp[0])
    before=shot.solve(frames,pipe.geom)
    proposal=before["box"]
    roi,n=shot.select_roi(frames,proposal)
    reference=burst.observed(frames,None,light=False,depth=True)
    target=np.array(proposal["left"])
    x,y=np.floor(target.min(0)).astype(int)
    u,v=np.ceil(target.max(0)).astype(int)
    area=np.s_[y:v,x:u]
    for a,b in zip(roi[2:],reference[2:],strict=True):
        require(np.array_equal(a[area],b[area]) and not a.flags.writeable,"ROI data")
    require(n==int(reliable(reference[2][area],reference[3][area]).sum())==int(reliable(*roi[2:]).sum()),"ROI count")
    require(fixed_session.depth_proof(proposal,reference,cam)==before["consensus"]["selected_proof"],"full proof")
    def load():
        for f in frames:
            stamp[0]+=1./30.
            meta=dict(frame=m.identity(f),rx_generation=gen,cam=cam,loc_ok=True,loc_error=False,dim=False)
            require(api(meta,f["raw"])["box"],"no contribution")
    load()
    require(not any(api.matching(gen+1,cam,frames)),"host generation")
    require(not any(api.matching(gen,dict(cam,fx=cam["fx"]+.01),frames)),"camera")
    f=frames[5]
    for key in ("generation","cfg_epoch","calib_id","frame_id","crc32","certificate","raw"):
        if key=="raw":new=bytes(bytearray(f[key]))
        elif key=="certificate":new=dict(f[key],tick=f[key]["tick"]+1)
        else:new=f[key]+1
        require(not api.matching(gen,cam,[dict(f,**{key:new})])[0],"bad hit "+key)
    after=shot.solve(frames,pipe.geom,source=api,gen=gen)
    require(after["consensus"]["shared"]==8,"no exact re-use")
    print("compute ms",before["ms"],after["ms"])
    def independent(a):
        v=copy.deepcopy(a)
        v.pop("ms");v["consensus"].pop("shared")
        return v
    require(independent(before)==independent(after),"numeric changed")
    stamp[0]+=.31
    require(not any(api.matching(gen,cam,frames)),"expired")
    print("PASS ROI equals full temporal Q6, 8 exact contributions, ID/CRC/tick/optical/profile/payload fences, expiration")


if __name__=="__main__":run()
