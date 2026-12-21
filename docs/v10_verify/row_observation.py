"""Scalar-only diagnostic of a nonmetric row image. No horizontal correction."""
from vertical_probe_v10 import (reg,ROOT,sys,np,cv2,need,digest,Path,json,describe,reliable,
                                 signed_support)
from luma_probe import levels,summary
from geometry_v10 import row_input
from udp_contest_v9 import Profile
from camera_board import path,ARCHIVE,sha
from collections import Counter
import hashlib,zlib,statistics

def profile(run):
    d=path(run)
    r=json.loads((d/"row.json").read_bytes())
    cert=json.loads((ARCHIVE/"timing"/(run+".json")).read_bytes())
    need(r["name"]==cert["run"]==run and cert["pass_internal"] and cert["private"] and
         cert["mode"]==r["profile"]=="row_diagnostic" and not cert["metric"] and
         cert["sources"]==sha(d/"row.json") and cert["preflight"]==sha(d/"row_preflight.json")
         and cert["port"]==52010 and Path(cert["file"]).resolve().is_relative_to(d)
         and sha(Path(cert["file"]))==cert["sha"],"unverified experiment")
    m=r["grid"]
    need(m["projection"]==sha(Path(reg.__file__)) and not m["metric"] and m["wire_id"]==0
         and m["epoch"]==cert["epoch"],"grid profile")
    blob=reg.nodes(m["coefficients"]).tobytes()
    need(hashlib.sha256(blob).hexdigest()==m["grid"]==cert["grid"] and zlib.crc32(blob)==m["crc"]
         and m["epoch"]==2+zlib.crc32(blob)%254,"node integrity")
    return Profile(epoch=m["epoch"]),blob,m

def observe(f):
    # Called after full packet, certificate, and exact row validation.
    need(2<=f["cfg_epoch"]<=255 and f["flags"]==13 and not f["calib_id"] and f["frac"]==6,"invalid optics")
    q,c=f["disp_q"],f["conf"]
    trusted=reliable(q,c)
    r=dict(frame=f["frame_id"],tick=f["certificate"]["tick"],crc=f["crc32"],
           fg=int(np.count_nonzero((q>=64)&(q<=6080))),loc_error=f["certificate"]["loc_error"],
           cycle=f["certificate"]["dt_cyc"],reliable=float(np.mean(trusted)*100.),
           high_of_reliable=float(np.mean(q[trusted]>=64*70)*100.) if trusted.any() else None,
           overlay=float(np.mean(signed_support(q,c))*100.),zncc=float(np.mean(c>=128)*100.))
    for eye,k in (("left","l"),("right","r")):
        a=np.ascontiguousarray(f["raw_"+eye])
        v=a[48:432,64:576]
        r[eye]=levels(a)
        r["mean_"+k]=int(v.sum())>>10
        r["clip_"+k]=int(np.count_nonzero(v>=248))>>10
    return r

def optical(f,coeff):
    # Use exactly the same raw-eye feature population as the identity
    # control. Vertical-only rectification never moves x or the left image.
    r=dict(frame=f["frame_id"],tick=f["certificate"]["tick"],crc=f["crc32"])
    pair=reg.candidates(f["raw_left"],f["raw_right"])
    if pair is None:return dict(r,usable=False,fit_allowed=False,reason=reg.FAIL)
    left,right=pair
    r.update(reg.fit(left,right))
    b,v,_,_=reg.system(left,right)
    r["residual_px"]=reg.stats(abs(v-b@coeff))
    px,py=np.rint(left).astype(int).T
    q,c=f["disp_q"],f["conf"]
    err=np.abs(q[py,px]/64.-(left[:,0]-right[:,0]))
    valid=reliable(q,c)
    for k,selection in (("reliable",valid),("refined",valid&(c>=128)),("overlay",signed_support(q,c))):
        mask=selection[py,px]
        if mask.sum()>=5:
            r[k]=dict(n=int(mask.sum()),abs_px=reg.stats(err[mask]),under2=float(np.mean(err[mask]<2.)))
    # Re-detect in the post-grid pixels too. Report these separately since
    # the detector is not guaranteed to find the same set of sites.
    other=reg.candidates(f["left"],f["right"])
    if other is not None:
        a,z=other
        r.update(aligned_abs=reg.stats(abs(a[:,1]-z[:,1])),aligned_n=len(a))
    return r

def summarize(rows,obs):
    a=summary(rows)
    if rows:a["overlay"]=statistics.median(r["overlay"] for r in rows)
    b=describe(obs)
    aligned=[t for t in obs if "aligned_abs" in t]
    if aligned:b.update(redetected=len(aligned),aligned_n=statistics.median(t["aligned_n"] for t in aligned),
             aligned_abs=np.median([t["aligned_abs"] for t in aligned],axis=0).tolist())
    return dict(photometry=a,alignment=b)
