"""Two independent geometric checks on proposed right-eye control grids.

Use only the original fit corners for a local lens check. All recorded
sessions are unblinded development inputs. No new camera identity, no
update to the board. The maps in this experiment never leave RAM.
"""
from pathlib import Path
import hashlib
from dev_pixels import cv2,np,require,sha,stamp,store,get,RESULTS
from geometry_v11.quality import row_grid, row_error
from hallway_replay import indices,linear
import row_audit as audit
from row_audit import archive
import calibration_envelope as checker
from handling_trial import capacity

RECORD="row_alignment_20261223_135327_364465.json"
SEAL="d28fe1c4d087aa6711bf73f083ee478a53b404933c22d3222c4e3347ff8877b2"
MODELS=("zero","local","lens")


def corner_test(raw,grid):
    """Invert the continuous bilinear control net at the subpixel corners."""
    model=np.frombuffer(grid,"<i2").reshape(31,41,4)/16.
    result=[]
    for side in range(2):
        camera=model[:,:,side*2:side*2+2]
        target=raw[:,side].reshape(-1,2)
        xy=target.copy()
        for _ in range(7):
            u=(xy[:,0]/16.).astype(int).clip(0,39)
            v=(xy[:,1]/16.).astype(int).clip(0,29)
            a,b=np.split(xy/16.-np.stack([u,v],axis=-1),2,axis=1)
            k=camera[v,u]
            x,y=camera[v,u+1]-k,camera[v+1,u]-k
            xy2=camera[v+1,u+1]-k-x-y
            mapped=k+x*a+y*b+xy2*a*b
            jac=np.stack([x+xy2*b,y+xy2*a],axis=-1)/16.
            xy-=np.linalg.solve(jac,(mapped-target)[...,None])[:,:,0]
        require(abs(mapped-target).max()<.002,"bad inversion")
        result.append(xy)
    valid=np.all([(a[:,0]>1.)&(a[:,1]>1.)&(a[:,0]<638.)&(a[:,1]<478.) for a in result],axis=0)
    require(valid.sum()>.94*len(valid),"grid coverage")
    return result[1][valid,1]-result[0][valid,1],valid


def hashes():
    return {p.name:sha(p) for p in [Path(__file__),Path(row_grid.__file__),
                   Path(checker.__file__),Path(audit.__file__),Path(row_error.__file__),
                   Path(archive.__file__),Path(__file__).with_name("hallway_replay.py")]}


def previous():
    path=RESULTS/RECORD
    require(sha(path)==SEAL,"signed diagnostics")
    base=get(path)
    require(base["development"] and base["sensor"]=="E97" and not base["live"] and
           base["versions"]==audit.sources() and len(base["inputs"])==27,"incompatible study")
    evidence=get(archive.local(RESULTS/archive.STATION/"summary.json"))
    archive.station()
    binding,_,grid=archive.decode(evidence["binding"]["wired"])
    require(binding==evidence["binding"] and hashlib.sha256(grid).hexdigest()==binding["grid"],"map")
    return grid,base["inputs"]


def maps(grid,rows,held):
    # No contribution from this session. A repeated physical box may occur
    # in both sessions, but its identity, depth and dimensions are never used.
    require(held in (0,1),"batch")
    lessons=[np.array(r["cells"]).reshape(-1,7) for r in rows if r["session"]!=held]
    sets={"zero":grid}
    for method in MODELS[1:]:
        shift=row_grid.fit(lessons,method)
        sets[method]=row_grid.corrected(grid,shift)
    return sets


def resample(raw,lookup):
    mask,w=lookup
    return np.where(mask,linear(raw,*w),0).astype("u1")


def independent(l,r,q,c):
    """Round-trip, single-level LK at high-gradient points seeded by Q6.

    Only the *vertical* component is returned. No horizontal coordinates
    from LK are used as depth, geometry, coverage or replacement Q6.
    """
    mask=(((c&211)==195)&(q>=128)&(q<6144)).astype("u1")
    sources=cv2.goodFeaturesToTrack(l,2000,.004,7.,mask=mask,blockSize=5)
    if sources is None:return np.empty((0,3))
    u,v=np.rint(sources.reshape(-1,2)).astype(int).T
    dest=sources.copy()
    dest[:,0,0]-=q[v,u].astype('f')/64.
    opt=dict(winSize=(13,13),maxLevel=0,flags=cv2.OPTFLOW_USE_INITIAL_FLOW,
         criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,25,.0007))
    forward,ok,e=cv2.calcOpticalFlowPyrLK(l,r,sources,dest.copy(),**opt)
    back,ok2,_=cv2.calcOpticalFlowPyrLK(r,l,forward,sources.copy(),**opt)
    a=forward.reshape(-1,2)
    shift=(forward-dest).reshape(-1,2)
    cycle=np.linalg.norm((sources-back).reshape(-1,2),axis=1)
    select=(ok.ravel()==1)&(ok2.ravel()==1)&(cycle<.18)&(e.ravel()<14.)&(
        abs(shift[:,0])<.70)&(abs(shift[:,1])<1.5)&(a[:,0]>8)&(a[:,0]<631)&(a[:,1]>8)&(a[:,1]<471)
    return np.column_stack([dest.reshape(-1,2),shift[:,1]])[select]


def summaries(values):
    if not len(values):return dict(n=0)
    return dict(n=len(values),signed=float(np.median(values)),
                error=np.percentile(abs(values),[50,90,95,99]).tolist())


def test_burst(frames,grid):
    shift=indices(grid)[1]
    corner=[]
    tiles=[]
    for i in (0,3,7):
        f=frames[i]
        r=resample(f["raw_right"],shift)
        l,q,c=[np.ascontiguousarray(f[k]) for k in ("left","disp_q","conf")]
        measured=row_error.estimate(l,r,q,c,((i%4)*3,(i*5)%12))
        tiles.extend(row_error.cells(measured).tolist())
        corner.append(independent(l,r,q,c))
    lk=np.vstack(corner)
    # Pair features by the original left indices. dest is determined by
    # the original Q6 and left pixel only, never by the variant being tested.
    return np.array(tiles,dtype=float).reshape(-1,6),lk,corner


def compare(frames,grids):
    data={k:test_burst(frames,g) for k,g in grids.items()}
    out={k:dict(tiles=result[0].tolist(),lk_full=summaries(result[1][:,2]))
         for k,result in data.items()}
    joined={k:[] for k in data}
    for i in range(3):
        group={k:{(x,y):v for x,y,v in u[2][i]} for k,u in data.items()}
        # Keep subpixel index + ordinal; identical dest merges are very rare.
        paired=sorted(set.intersection(*(set(v) for v in group.values())))
        for k in joined:joined[k].extend(group[k][j] for j in paired)
    for k in out:
        a=np.asarray(joined[k])
        out[k]["lk_joint"]=summaries(a)
    return out


def audit_grids():
    cv2.setNumThreads(1)
    before=hashes()
    grid,approved=previous()
    _,poses,_=checker.load()
    packs=[]
    unique=set()
    for held,name in enumerate((archive.EARLY,archive.SESSION)):
        grids=maps(grid,approved,held)
        ref=None
        boards={}
        for k,m in grids.items():
            err,valid=corner_test(poses,m)
            if ref is None:ref=valid
            require(np.array_equal(valid,ref),"different corner subsets")
            boards[k]=dict(core=summaries(err),model=hashlib.sha256(m).hexdigest())
            print("board",held,k,boards[k]["core"],flush=True)
        examples=[]
        expected={a["ref"] for a in approved if a["session"]==held}
        for split in ("empty_ref","dev_tune"):
            for key,frames,cam in archive.bursts(archive.session(name),split):
                capacity()
                require(key not in unique and key in expected,"input")
                require(np.array_equal(resample(frames[-1]["raw_right"],indices(grid)[1]),
                                      frames[-1]["right"]),"meaning")
                unique.add(key)
                examples.append(dict(ref=key,cases=compare(frames,grids)))
                print("camera",len(unique),flush=True)
        summary={}
        for mode in MODELS:
            batch=[entry["cases"][mode] for entry in examples]
            series=np.array([a["lk_joint"]["error"] for a in batch if a["lk_joint"]["n"]>=10])
            val=np.vstack([np.array(a["tiles"]).reshape(-1,6) for a in batch])
            summary[mode]=dict(blocks=summaries(val[:,4]),groups=len(series),
               lk_group_median=np.median(series,axis=0).tolist(),
               lk_features=sum(a["lk_full"]["n"] for a in batch),
               lk_matched=sum(a["lk_joint"]["n"] for a in batch))
            print("test",held,mode,summary[mode],flush=True)
        packs.append(dict(index=held,board=boards,entries=examples,summary=summary))
    require(len(unique)==27 and before==hashes(),"drift")
    p=RESULTS/("map_residual_"+stamp()+".json")
    print(p.name,store(p,dict(versions=before,calibration=checker.DIGEST,held_by="session",inputs=SEAL,
                            groups=packs,live=False,development=True,adjusted_firmware=False)))


if __name__=="__main__":audit_grids()
