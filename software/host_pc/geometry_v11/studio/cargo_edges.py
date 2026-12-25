"""Cross-check a standing cloud group against both images on the same exposure.

The measured support normal fixes the vertical vanishing direction. Two
horizontal gradient profiles are evaluated independently, without scanning
disparities. Do not use edge offsets to replace a raw depth or estimate sides.
"""
import numpy as np


def tracks(x,y,rows,down,cam):
    # project a world vertical through (x,y). The denominator remains finite
    # at zero pitch, where the Cartesian vanishing point is at infinity.
    vx,vy,vz=down
    den=cam["fy"]*vy-vz*(y-cam["cy"])
    if abs(den)<.12*cam["fy"]:raise ValueError("indeterminate_vertical")
    return (x[:,None]+(cam["fx"]*vx-vz*(x[:,None]-cam["cx"]))*
                          ((rows-y)/den)[None,:])


def peaks(image,x,y,rows,n,cam,extent):
    a=max(4,round(x-extent))
    b=min(image.shape[1]-4,round(x+extent))
    if a>=b:return []
    at=np.arange(a,b+1)
    uv=np.rint(tracks(at,y,rows,n,cam)).astype(np.int32)
    ok=(uv>=3)&(uv<=image.shape[1]-4)
    ix=np.clip(uv,3,image.shape[1]-4)
    jump=(image[rows,ix+2].astype(np.float32)+image[rows,ix+3]-
          image[rows,ix-2]-image[rows,ix-3])*.5
    jump=np.clip(jump,-28.,28.)*ok
    strength=np.mean(jump,axis=1)
    votes=jump*np.sign(strength)[:,None]>=7.
    valid=((np.abs(strength)>=6.)&(votes.sum(axis=1)>=len(rows)*.45)&
          (votes[:,:len(rows)//2].sum(axis=1)>=2)&(votes[:,len(rows)//2:].sum(axis=1)>=2))
    # Keep separate peaks. Adjacent gradient taps do not count as more sides.
    merit=np.where(valid,np.abs(strength)/(1.+((at-x)/extent)**2),0.)
    peaks=[]
    for j in range(5):
        k=int(merit.argmax())
        if merit[k]<=0.:break
        peaks.append((float(merit[k]),int(at[k]),bool(strength[k]>0.)))
        merit[max(0,k-4):k+5]=0.
    return peaks


def proof(data,cam,report):
    """How many distinct sides have same-polarity stereo and foreground support?"""
    if not report.get("available"):return []
    left,right,q,c=data
    floor=report["floor"]
    u0,v0,u1,v1=report["component"]["window"]
    height=v1-v0+1
    width=u1-u0+1
    y=v0+.58*(height-1)
    rows=np.unique(np.rint(np.linspace(y-.255*height,y+.255*height,17)).astype("i"))
    if len(rows)<8:return []
    n=floor["down"]
    d=cam["fx"]*cam["baseline_mm"]/report["component"]["middle_z_mm"]
    extent=min(64.,max(10.,width*.27))
    offset=min(12,max(6,round(width*.09)))
    witnesses=[]
    for side,border in ((1,u0),(-1,u1)):
        l=peaks(left,border,y,rows,n,cam,extent)
        r=peaks(right,border-d,y,rows,n,cam,extent+.24*d)
        pairs=[]
        for a,x,b in l:
            for k,u,t in r:
                delta=x-u
                if b==t and d*.60-1.<delta<d*1.45+1.:
                    grade=min(a,k)/(1.+((delta-d)/(.22*d+1.))**2)
                    pairs.append((grade,x,u))
        for grade,x,u in sorted(pairs,reverse=True)[:3]:
            if side*(report["pixel"][0]-x)<3. or side*(report["record"]["right"][0]-u)<3.:
                continue
            lines=tracks(np.array([x,u]),y,rows,n,cam)
            wall=lines[0]-lines[1]
            inside=np.rint(lines[0]).astype("i")
            patch=inside[:,None]+side*np.array([offset-2,offset,offset+2])
            outer=inside[:,None]-side*np.array([10,13,16])
            all_cols=np.hstack((patch,outer))
            if all_cols.min()<0 or all_cols.max()>=640:continue
            codes=q[rows[:,None],all_cols]/64.
            bits=c[rows[:,None],all_cols]
            valid=((bits&18)==2)&(codes>=2.)&(codes<96.)
            # Inside samples are independent Q6 values near the projected
            # line. Their difference can include the slant of the face.
            tolerance=1.+offset*wall/cam["fx"]*1.75
            inside=valid[:,:3] & (abs(codes[:,:3]-wall[:,None])<=tolerance[:,None])
            exterior=valid[:,3:] & (codes[:,3:]<wall[:,None]-.30)
            near=int(inside.any(1).sum())
            far=int(exterior.any(1).sum())
            if near>=.40*len(rows) and far>=.30*len(rows):
                witnesses.append(dict(side="left" if side==1 else "right",y=float(y),
                       u=int(x),right_u=int(u),rows=int(len(rows)),inner=near,outer=far))
                break
    return witnesses
