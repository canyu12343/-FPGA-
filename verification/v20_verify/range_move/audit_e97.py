"""Within-burst shifts on E97 development. Aggregate scalar stdout only."""
from collections import Counter,defaultdict
from hashlib import sha256
from pathlib import Path
import json
import sys

V=Path(__file__).resolve().parents[1]
if (__name__!='__main__' or not (sys.dont_write_bytecode and sys.flags.no_user_site
    and sys.flags.utf8_mode) or len(sys.argv)!=1):
    raise SystemExit("use python -s -B -X utf8 audit_e97.py")
sys.path[:0]=[str(V/"registration"),str(V)]
from rim_accelerate import budget
budget.LIMIT=212*budget.MIB
budget.reserve()
import observations as obs
from geometry_v11 import panels
from geometry_v11.joint import lines
from udp_contest_v9 import reliable
from dev_roll import np,cv2
d=obs.d
cv2.setNumThreads(1)
cv2.ocl.setUseOpenCL(False)
PIN='32edc8ec8cd0386f795af6096f7471ecf3adb0039b61836c448b430a5dae808f'


def load():
    path=V.parents[1]/'.sim_out/v20/registration/first01/predictions.json'
    buf=path.read_bytes()
    d.require(path.resolve()==path and sha256(buf).hexdigest()==PIN
              and path.with_suffix('.sha256').read_text('ascii').strip()==PIN,
              'wrong_numerical_control')
    saved=json.loads(buf)
    d.require(saved['development_only'] is True and saved['kind']=='v20_photometric_registration'
              and saved['operator_confirmed'] is saved['fit']['publishable'] is False
              and saved['accuracy_verified'] is saved['blind'] is saved['board'] is False
              and saved['checked_exposures']==216 and len(saved['rows'])==27,'not_development')
    return saved['rows'],saved['camera']


def mask(corners,cam,size):
    inner=np.zeros(size,bool)
    full=np.zeros(size,np.uint8)
    p=np.rint(panels.project(corners,cam)).astype(np.int32)
    cv2.fillConvexPoly(full,cv2.convexHull(p),1)
    for high,axis in np.argwhere(lines.facing(corners,cam)):
        bit=int(lines.BITS[axis])
        a,b=lines.BITS[lines.BITS!=bit]
        four=high*bit+np.array([0,a,a+b,b])
        small=np.zeros_like(full)
        cv2.fillConvexPoly(small,p[four],1)
        inner |= cv2.erode(small,np.ones((15,15),'u1')).astype(bool)
    outer=~cv2.dilate(full,np.ones((49,49),'u1')).astype(bool)
    d.require(not (outer&inner).any(),'overlap')
    return inner,outer


def shifts(raw,region,tile):
    # Select one site per tile by position alone, no residual-based screening.
    y,x=np.nonzero(region)
    if not len(y):
        return None
    key=(y//tile)*1000+x//tile
    r=(y%tile-(tile-1)*.5)**2+(x%tile-(tile-1)*.5)**2
    order=np.lexsort((r,key))
    chosen=order[np.r_[True,np.diff(key[order])!=0]]
    key=key[chosen]
    left=((key//1000+key%1000)%2)==0
    if len(key)<24 or min(left.sum(),(~left).sum())<8:
        return None
    values=np.asarray([frame['disp_q'][y[chosen],x[chosen]] for frame in raw],float)/64.
    row=values-np.median(values,axis=0)
    def location(g):
        k=np.zeros(8)
        for _ in range(5):
            w=1./(1.+((g-k[:,None])/.30)**2)
            k=(w*g).sum(1)/w.sum(1)
        return k-k.mean()
    return location(row),location(row[:,left]),location(row[:,~left]),len(chosen)


def rms(x):
    return float(np.sqrt(np.mean(np.asarray(x)**2)))


def observe(frames,cam,box):
    inner,outer=mask(np.asarray(box['corners']),cam,frames[0].shape)
    common=np.ones(inner.shape,bool)
    for frame in frames:
        q=frame['disp_q']
        common &= reliable(q,frame['conf'])&(q>64)&(q<96*64)
    return shifts(frames,common&inner,4),shifts(frames,common&outer,16)


def evaluate():
    budget.check()
    rows,camera=load()
    used=set()
    counts=Counter()
    values=defaultdict(list)
    pairs=[]
    for key,frames,cam in obs.samples():
        budget.check()
        d.require(obs.ungraded() and key in rows and key not in used
                  and len(frames)==8 and key==d.digest(frames) and cam==camera,'changed_window')
        used.add(key)
        base=rows[key]['refine']
        if 'dims' not in base:
            counts['no_box']+=1
            del frames
            continue
        fg,bg=observe(frames,cam,base)
        d.require(key==d.digest(frames),'input_changed')
        del frames
        if fg is not None:
            values['target_cells'].append(fg[3])
        if bg is not None:
            values['exterior_cells'].append(bg[3])
        if fg is None or bg is None:
            counts['both_short' if fg is bg else 'target_short' if fg is None else 'exterior_short']+=1
            continue
        a,b=fg[0],bg[0]
        pairs.append((a,b))
        counts['compared']+=1
        counts['improved']+=int(rms(a-b)<rms(a))
        counts['worse']+=int(rms(a-b)>rms(a))
        for name,w in (('target',a),('exterior',b),('corrected',a-b),
                       ('target_split',fg[1]-fg[2]),('exterior_split',bg[1]-bg[2])):
            values[name].append(rms(w))
        values['time_shifted'].append(np.mean([rms(a-np.roll(b,k)) for k in range(1,8)]))
    d.require(used==set(rows) and obs.ungraded() and counts['no_box']==8 and
              sum(counts[k] for k in ['no_box','compared','target_short','exterior_short',
                                      'both_short'])==27,'incomplete')
    result=dict(counts=dict(counts),statistics={
        k:{'n':len(v),'p50_p90':np.round(np.percentile(v,[50,90]),6).tolist()}
        for k,v in values.items()})
    if pairs:
        a,b=np.stack(pairs,axis=1)
        result.update(pooled=dict(before=rms(a),after=rms(a-b),exterior=rms(b),
                     cosine=float(np.sum(a*b)/np.sqrt(np.sum(a*a)*np.sum(b*b)))
                     if rms(a)*rms(b)>0 else None))
    result.update(peak=budget.check(),same_burst=True,metric_labels=False,live=False)
    print(json.dumps(result,allow_nan=False))


evaluate()
