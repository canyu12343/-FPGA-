"""Cross-check signed scores, independently check exact xy and CRC for every pixel."""
from rtl_pairs_v10 import (get,Path,sys,sha,files,COUNT,WH,OUT,require,np,store,
                           checked_run,zlib,hashlib,re)
GRID="grid=identity epoch=1 crc=5a0a959d verified=1 commit_wait=3730"

def pixels(b):
    require(len(b)==6*WH,"incomplete core output")
    def a(i,d='u1'):return np.frombuffer(b,d,WH,i*WH).reshape(720,1280)
    return a(0),a(1),a(2,'<u2'),a(4),a(5)

def counters(row):
    info={}
    for word in row.split():
        k,v=word.split('=')
        require(k not in info,"duplicate key")
        info[k]=v if k=='crc32' else float(v) if k=='fps_at_100M' else int(v)
    return info

def frame(d,rec,loc,r):
    j=rec["frame"]
    require(j==loc["locator"]==r["frame"],"wrong frame id")
    require(all(r[k]==WH for k in ("cam","input_end","st","fwd","rev","lrc","ref","fill")),"pixel loss")
    require(all(r[k]==0 for k in ("blocked_rev","win_stall","other_stall","ii_gap","rj_full",
                                   "rj_err","bad","drop","reason","gen")),"loss, error or stall")
    require(r["loc"]==r["obs"]==r["ok"]==1 and r["cycles"]==WH+r["drain"],"bad frame")
    src=(d/f"lr_{j:03d}.bin").read_bytes()
    require(hashlib.sha256(src).hexdigest()==rec["sha"],"stimulus changed")
    data=(d/f"depth_{j:03d}.bin").read_bytes()
    l,rgt,q,c,b=pixels(data)
    want=np.frombuffer(src,"u1").reshape(2,720,1280).copy()
    # Bilinear remapping: the four-source stencil fails on right and bottom.
    want[:,-1,:]=0
    want[:,:,-1]=0
    require(np.array_equal(l,want[0]) and np.array_equal(rgt,want[1]),"identity remap shifted")
    require(f"{zlib.crc32(data[WH*2:WH*4]):08x}"==r["crc32"],"per-plane CRC")
    require(r["zncc"]==int(b.sum()) and np.array_equal(c>>7,b),"refinement flags")
    require(not np.any((q!=65535)&(q>96*64)) and not np.any((q==65535)&(b!=0)),"Q6 encoding")
    return dict(status=r,locator=loc,seq=j,sha=hashlib.sha256(data).hexdigest(),valid=int((q!=65535).sum()))

def entries(d,idx,partial=False):
    lines=(d/"run.log").read_text(encoding='utf-8-sig').splitlines()
    require(lines[0]==GRID and (partial or len(lines)==2*COUNT+1),"grid, format or frame count")
    for rec in idx['rows']:
        j=rec['frame']
        if partial and (len(lines)<=2*j or not (d/f"depth_{j:03d}.bin").exists() or
                        (d/f"depth_{j:03d}.bin").stat().st_size<WH*6):break
        yield frame(d,rec,counters(lines[2*j-1]),counters(lines[2*j]))

def check(d):
    idx=get(d/"index.json")
    require(files(d)==idx,"sources, executable inputs or TRAIN pairs changed")
    data=list(entries(d,idx))
    require(len(data)==COUNT,"missing streams")
    for j in (83,84):
        a,b=data[j-1],data[idx["rows"][j-1]["original"]-1]
        require(a["sha"]==b["sha"],"stale pair RAM or history bleed")
        require(dict(a["locator"],locator=0)==dict(b["locator"],locator=0),"locator history bleed")
    pts=[r["status"]["cycles"] for r in data]
    require(len({e["sha"] for e in data[:80]})==80,"duplicated stimuli")
    summary=dict(train_only=True,physical=False,board=False,source=d.name,recipe=idx["recipe"],
                 exporter=sha(Path(__file__)),simulator=sha(d/"veril/check.exe"),manifest=sha(d/"index.json"),
                 frames=COUNT,inputs=80,controls=4,active_luma=COUNT*WH*2,
                 cycles=[min(pts),max(pts)],runlog=sha(d/"run.log"),samples=data)
    h=store(OUT/(d.name+".json"),summary,True)
    return f"PASS {COUNT} frames, cycles {min(pts)}..{max(pts)}, {h}"

if __name__=="__main__":
    d=checked_run(sys.argv[1])
    if len(sys.argv)==2:print(check(d))
    else:
        for r in entries(d,get(d/"index.json"),True):print(r["seq"],r["valid"],r["locator"])
