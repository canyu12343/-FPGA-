"""The extra locator must not perturb any pixel or take a previous credit."""
from attached_replay import (stage_job,destination,commands,checked_run,get,sha,Path,
                            require,store,sys,OUT,COUNT,WH,hashlib,np,pixels)
from rtl_replay_check import GRID,counters
from geometry_v10.tile_gate import evidence
from tile_replay import labels
import zlib

def audit(name):
    d=destination(name)
    design=get(d/"design.json")
    assert_stage=stage_job(d,design["stage"])
    require(design==assert_stage,"source drift")
    cfg=get(d/"commands.json")
    orig=checked_run(cfg["source"])
    n=cfg["frames"]
    require(cfg==commands(d,orig.name,n),"stimulus or reference mismatch")
    lines=(d/"run.log").read_text(encoding="utf-8-sig").splitlines()
    require(len(lines)==4*n+1 and lines[0]==GRID,"grid verification or frame loss")
    prior=(orig/"run.log").read_text(encoding="utf-8-sig").splitlines()
    side=[]
    for j,item in enumerate(cfg["items"],1):
        rec=[counters(l) for l in lines[4*j-3:4*j+1]]
        hint=next(r for r in rec if "hint" in r)
        loc=next(r for r in rec if "locator" in r)
        credit=next(r for r in rec if "credit" in r)
        stat=next(r for r in rec if "frame" in r)
        require(hint["hint"]==loc["locator"]==credit["credit"]==stat["frame"]==j==item["frame"],"token")
        old=counters(prior[j*2])
        require({k:v for k,v in stat.items() if k not in ("drain","cycles","fps_at_100M")}==
                {k:v for k,v in old.items() if k not in ("drain","cycles","fps_at_100M")},"main-pipe counters")
        require(stat["cycles"]==credit["cycles"]==max(credit["hint_time"],credit["legacy_time"],WH+stat["drain"])
                and stat["cycles"]==WH+stat["drain"] and credit["hint_time"]==hint["time"]
                and min(credit["legacy_time"],credit["hint_time"])>WH,"early completion")
        b=(d/f"depth_{j:03d}.bin").read_bytes()
        require(len(b)==6*WH and hashlib.sha256(b).hexdigest()==item["output"] and
                zlib.crc32(b[WH*2:WH*4])==int(stat["crc32"],16),"not bit-identical")
        l,_,q,c,_=pixels(b)
        enabled=item["ok"]
        if enabled:
            ev=evidence(l,q,c,item["cfg"])
            slots,wins=labels(ev["mask"])
            require(slots<=255 and int(ev["mask"].sum())==hint["tiles"] and not hint["flags"],"stale command or overflow")
        else:
            slots,wins=0,[]
            require(hint["flags"]==16 and hint["tiles"]==0,"unconfigured output")
        num=hint["mask"].bit_count()
        require(hint["mask"]==(1<<num)-1,"mask")
        hs=[tuple(hint[f"{k}{i}"] for k in ("x","y","X","Y","n")) for i in range(4)]
        require(not any(any(w) for w in hs[num:]) and len(set(hs[:num]))==num and
                [w[-1] for w in wins[:4]]==[w[-1] for w in hs[:num]] and set(hs[:num])<=set(wins),"wrong candidate")
        side.append(dict(frame=j,source=item["output"],hint=hint,legacy=loc,credits=credit,labels=slots,
                         cycles=stat["cycles"],stall=stat["other_stall"]+stat["win_stall"],drops=stat["drop"]))
    times=[r["cycles"] for r in side]
    report=dict(name=name,full=n==COUNT,physical=False,train_only=True,board=False,design=sha(d/"design.json"),
            inputs=sha(d/"commands.json"),stage=design["stage"],source=orig.name,log=sha(d/"run.log"),
            simulator=sha(d/"veril/check.exe"),checker=sha(Path(__file__)),frames=n,pixels=n*WH,bit_equal=True,
            min_cycles=min(times),max_cycles=max(times),later=sum(r["credits"]["hint_time"]>r["credits"]["legacy_time"] for r in side),
            samples=side)
    print(name,n,report["min_cycles"],report["max_cycles"],"later",report["later"],
          store(OUT/(name+".json"),report,True),flush=True)
    return report
if __name__=="__main__":audit(sys.argv[1])
