"""Observe the identity-grid wire format without storing a camera raster.

The hardware Q6 codes and confidence bits are immutable. Sparse registration
supplies a vertical residual only. There is no disparity search or physical
distance output, just a photometric check of the supplied correspondence.
"""
from subpixel_axes import align,cv2,np,Path,time,sys,json,socket,ROOT,H,W
from live_rate import need, digest, audit, BASE
from contest_record_v9 import new_run, Session, dump
from udp_contest_v9 import SOURCE, Decoder, Profile, reliable
from contest_native_v9 import BufferedReceiver
from collections import Counter
import threading,math,re,zlib

def identity(a,b):
    need(a.shape==b.shape==(H,W) and a.dtype==b.dtype==np.uint8,"raster")
    return int(np.count_nonzero(a[:-1,:-1]!=b[:-1,:-1])+
               np.count_nonzero(b[-1,:])+np.count_nonzero(b[:-1,-1]))

def patch(src,x,y):
    u,v=np.meshgrid(np.arange(-2,3,dtype="f"),np.arange(-2,3,dtype="f"))
    window=cv2.remap(src,np.ascontiguousarray(x[:,None]+u.ravel(),dtype="f"),
        np.ascontiguousarray(y[:,None]+v.ravel(),dtype="f"),cv2.INTER_LINEAR).astype("f")
    window-=window.mean(axis=1,keepdims=True)
    amp=np.linalg.norm(window,axis=1)
    return window/np.maximum(amp,1.e-6)[:,None],amp/5.

def consistency(l,r,q,mask,dy):
    if not math.isfinite(dy) or abs(dy)>H//8:return dict(usable=False,reason="vertical_range")
    v,u=np.mgrid[5:H-5:6,5:W-5:6]
    y,x=v[mask[v,u]],u[mask[v,u]]
    d=q[y,x].astype("f")/64.
    good=(x-d>=3)&(y-abs(dy)>=3)&(y+abs(dy)<H-4)
    x,y,d=x[good].astype('f'),y[good].astype('f'),d[good]
    if len(x)<70:return dict(usable=False,reason="few_valid",n=len(x))
    a,std=patch(l,x,y)
    # Apply one texture gate to every trial, independent of right-eye
    # appearance. Negative control holds FPGA disparity and reverses dy.
    keep=std>=6.
    if keep.sum()<70:return dict(usable=False,reason="few_textured",n=int(keep.sum()))
    res=dict(usable=True,valid=int(len(x)),textured=int(keep.sum()))
    for k,tx,ty in (("same_index",x,y),("hardware",x-d,y),
                    ("vertical_probe",x-d,y-dy),("reverse",x-d,y+dy)):
        b,_=patch(r,tx,ty)
        sim=np.sum(a*b,axis=1)[keep]
        res[k]=dict(median=float(np.median(sim)),mean=float(np.mean(sim)),
                    strong=float(np.mean(sim>=.7)))
    return res

def examine(f):
    need(f["calib_id"]==0 and f["cfg_epoch"]==1 and f["flags"]==13 and f["frac"]==6 and
         zlib.crc32(f["raw"])==f["crc32"],"wrong profile or CRC")
    x={k:np.ascontiguousarray(f[k]) for k in ("left","right","raw_left","raw_right","disp_q","conf")}
    mismatch=[identity(x["raw_"+k],x[k]) for k in ("left","right")]
    stats=dict(frame=f["frame_id"],tick=f["certificate"]["tick"],crc=f["crc32"],
               generation=f["generation"],identity_mismatches=mismatch)
    if any(mismatch):return dict(stats,usable=False,reason="identity_mismatch")
    q=x["disp_q"]
    c=x["conf"]
    mask=reliable(q,c)
    count=int(mask.sum())
    need(count==H*W-f["certificate"]["excluded"],"certificate count")
    stats.update(valid=count,refined=int(np.sum(c>>7)),valid_percent=100.*count/(H*W),
                 valid_refined=int(np.count_nonzero(mask&(c>=128))))
    if count:
        stats["disparity_px_quantiles"]=np.quantile(q[mask]/64.,[.1,.5,.9]).tolist()
    optical=align(x["raw_left"],x["raw_right"])
    stats.update(vertical=optical)
    if not optical['usable']:return dict(stats,usable=False,reason=optical['reason'])
    photo=consistency(x["left"],x["right"],q,mask,optical["dy"][1])
    return dict(stats,usable=photo["usable"],reason=photo.get("reason"),correlation=photo)

def summarize(rows):
    picked=[r for r in rows if r["usable"]]
    good=[r for r in rows if not any(r["identity_mismatches"])]
    bad=[r for r in rows if not r["usable"]]
    out=dict(frames=len(rows),exact_identity=len(good),usable=len(picked),
             errors=dict(Counter(r.get("reason","unknown") for r in bad)))
    if good:
        out.update(percent_valid_median=float(np.median([r["valid_percent"] for r in good])),
            refined_percent_median=float(np.median([r["refined"]*100./(W*H) for r in good])))
    if picked:
        out["dy_median"]=float(np.median([r["vertical"]["dy"][1] for r in picked]))
        out["median_of_frame_medians"]={k:float(np.median([r["correlation"][k]["median"] for r in picked]))
                  for k in ("same_index","hardware","vertical_probe","reverse")}
        out["probed_improved"]=sum(r["correlation"]["vertical_probe"]["mean"]>
                                   r["correlation"]["hardware"]["mean"] for r in picked)
    return out

def run(folder,duration):
    need(folder.parent.parent==ROOT/"board_test_kit/results_v10" and folder.parent.name.startswith("wired_")
         and 8<=duration<=60,"scope")
    folder.mkdir()
    stop=threading.Event()
    p=Profile()
    rx=BufferedReceiver(p)
    sampled=[]
    ids=set()
    cv2.setNumThreads(1)
    cv2.setRNGSeed(3093)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.bind(("",SOURCE[1]))
        d=new_run()
        session=Session(d,p,None,source="udp_headless")
        print(d,flush=True)
        thread=threading.Thread(target=rx.run,args=(s,stop),daemon=True)
        t=start=time.perf_counter()
        thread.start()
        reason=""
        try:
            while time.perf_counter()-start<duration:
                if rx.closed:raise RuntimeError(rx.failure or "closed")
                session.collect(rx)
                now=time.perf_counter()
                _,frames,_,_=rx.read(now)
                if now>=t and frames and 0<=now-frames[-1]["seconds"]<.3:
                    frame=frames[-1]
                    key=(frame["frame_id"],frame["certificate"]["tick"])
                    if key not in ids:
                        t=now+.48
                        ids.add(key)
                        rec=examine(frame)
                        sampled.append(rec)
                        print(len(sampled),key[0],rec.get("valid_percent"),rec["usable"],flush=True)
                stop.wait(.01)
        except BaseException as e:
            reason=str(e) or type(e).__name__
            raise
        finally:
            stop.set()
            thread.join(2.)
            if thread.is_alive():reason="reader_still_active"
            session.finish(rx,time.perf_counter(),reason or rx.failure)
    receipt=audit(d.name)
    observed={(v["frame_id"],v["certificate"]["tick"],v["crc32"],v["generation"])
              for v in [json.loads(line) for line in (d/"frames.jsonl").read_bytes().splitlines()]}
    need(len(ids)==len(sampled) and all((v["frame"],v["tick"],v["crc"],v["generation"]) in observed
            for v in sampled),"unconfirmed frame")
    results=dict(session=d.name,stats=summarize(sampled),samples=sampled,physical_accuracy=False,
           calibrated=False,metric=False,unchanged_disparity=True,nominal_spacing_s=.48,
           session_files=receipt["inputs"],source={f.name:digest(f) for f in
           (Path(__file__),Path(__file__).with_name("subpixel_axes.py"),ROOT/"software/host_pc/udp_contest_v9.py")})
    with (folder/"summary.json").open("x",encoding="utf-8") as out:out.write(dump(results)+"\n")
    print(results["stats"],flush=True)
    need(sampled and len(sampled)==results["stats"]["exact_identity"],"identity check incomplete")

def test():
    cv2.setNumThreads(1)
    cv2.setRNGSeed(3093)
    a=cv2.GaussianBlur(np.random.default_rng(612).integers(0,256,(H,W),"u1"),(5,5),1.)
    mask=np.ones_like(a,bool)
    d=np.full(a.shape,17*64,dtype="u2")
    for dy in (-4,2,0):
        b=cv2.warpAffine(a,np.float32([[1,0,-17],[0,1,-dy]]),(W,H))
        x=consistency(a,b,d,mask,dy)
        need(x["vertical_probe"]["median"]>.999 and x["same_index"]["median"]<.20,"probe sign")
        if dy:need(x["reverse"]["median"]<.25 and x["hardware"]["median"]<.5,"negative control")
    need(not consistency(a,a,d,~mask,0)["usable"] and
         not consistency(d.astype("u1"),a,d,mask,0)["usable"],"weak texture")
    b=a.copy()
    b[-1]=0
    b[:,-1]=0
    need(not identity(a,b),"valid border")
    b[-1,-1]=1
    b[7,7]^=1
    need(identity(a,b)==2,"bad border and pixel")
    print("PASS fixed Q6 displacements, two signed vertical offsets, flat region, invalid mask and identity checks")
if __name__=="__main__":
    if sys.argv[1:]==["--test"]:test()
    else:run(Path(sys.argv[1]).resolve(),int(sys.argv[2]))

