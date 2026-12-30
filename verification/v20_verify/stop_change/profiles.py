"""Inspect missing edges on selected eight-frame inputs only. Reports have no grades."""
from pathlib import Path
import sys
from zlib import crc32
import cv2

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'in_motion'))
from ledger import mr, np, ensure, pulses, output, path
from planar_boundary import observed, split
from extent_diagnosis import probe
from geometry_v11.v20 import extent


def selected(label, seal):
    """Diagnostic subset. For a result, run the full attestations separately."""
    cv2.setNumThreads(1)
    scan, meta=pulses(path(output(label),"scan.json"),seal)
    folder,_,start,doc,ids=mr.receipt(scan["suite"],scan["source"])
    ensure(meta['synthetic'] and not meta['physical'] and not meta['blind'] and
           meta['first_index']==0 and meta['frame_count']==mr.COUNT,"wrong_input")
    checked=set()
    for visit in scan["session"]["events"]:
        ensure(visit['stationary'] and not visit['incomplete'],"bad_exposure")
        burst=[]
        for i in range(visit['first']-1,visit['first']+7):
            slot, index = divmod(i,mr.N)
            if slot not in checked:
                mr.verify_slot(folder,slot,start,doc['slots'][slot])
                checked.add(slot)
            p=path(mr.location(folder,slot),'stream.bin')
            with p.open('rb') as f:
                n=mr.W*mr.H*7
                f.seek(n*index)
                data=f.read(n)
            ensure(len(data)==n and crc32(data)==meta['native_crc'][i], "raw_exposure")
            burst.append(np.frombuffer(data,mr.wire.DTYPE).reshape(mr.H,mr.W))
        yield visit['generation'],meta['cam'],burst


def profiles(p,side):
    start, direction = side['start'], side['inward']
    theta, hinge, d, _, _ = p.rib([p.l,p.h])
    x = np.arange(np.floor(start-p.margin-8), start+p.margin+8, .25)
    v = np.linspace(.16, .8, min(111, int(p.height*.66)))
    y = p.t+v[:,None]*p.height
    shift=observed.plane(x,theta,hinge,d,p.f)
    logs=np.stack([p.image(i,x,y,shift) for i in (0,1)])
    return x,y,theta,hinge,d,logs


def diagnose(p):
    for side in probe.scores(p):
        if side['passes']:continue
        start,limit,direction=side['start'],side['limit'],side['inward']
        print('side',side['side'],side['diagnosis'],'start margin limit',round(start,2),
              p.margin,round(limit,2),'pre/post',
              [(round(s['u'],2),round(s['score'],2)) for s in (side['before_support'],side['best'])])
        x,y,t,h,d,rows=profiles(p,side)
        score=observed.responses(rows)
        peaks=observed.peaks(x,score,start,limit,direction,p.margin)
        print('optical peaks, aligned?',[(round(float(u),2),observed.coincident(rows,x,u)) for u in peaks])
        g=rows[:,:,8:]-rows[:,:,:-8]
        u=x[4:-4]
        inside=(abs(u-start)<p.margin)&((u-limit)*direction<=0.)
        strengths=score[4:-4]
        print('support max',round(float(strengths[inside].max()),3))
        for k in (0,1):
            parts=[]
            for band in np.array_split(g[k],4):
                field=np.mean(band,axis=0)
                index=np.argmax(np.where(inside,abs(field),-1))
                parts.append((round(float(u[index]),2),round(float(field[index]),1)))
            print('eye',k,parts)
        ray=p.s.rays@p.basis.T
        valid=ray[:,2]>.1
        X,Y=(ray[valid,:2]*p.f/ray[valid,2:]).T
        Q=p.s.code[valid]/ray[valid,2]
        pred=observed.plane(X,t,h,d,p.f)
        ok=[float(a) for a in u[inside] if observed.separates((X,Y,Q),pred,a,direction,p.t,p.height,p.s.step,p.radius)]
        print('3-band step interval', (min(ok), max(ok), len(ok)) if ok else 'none')


if __name__=='__main__':
    for index, c, first in selected(*sys.argv[1:]):
        print('VISIT', index)
        p=extent.Occupancy(extent.Scene(first,c))
        diagnose(p)
