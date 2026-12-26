"""Try to inflate rates by repeating or dropping frames, moving windows and mixing receipts."""
from copy import deepcopy
import random

from dev_roll import require
from geometry_v11.v19.throughput import distinct, window
from verify_chain import score


def counts():
    rng = random.Random(729)
    for _ in range(180):
        # Timestamps are integers; the brute-force oracle also tries starts
        # halfway between events and exact endpoint ties.
        end = rng.randint(10,70)
        samples = sorted(rng.randrange(-1,end+2) for _ in range(rng.randint(0,200)))
        oracle = [sum(s<=t<s+10. for t in samples) for s in
                  (i*.5 for i in range(2*(end-10)+1))]
        check = window(samples,0,end)
        require((check["min_count"],check["max_count"]) == (min(oracle),max(oracle)), "bad window extrema")
    a = distinct([(i/42,i) for i in range(420)],0.,10.)
    b = distinct([(i/42,i//2) for i in range(420)],0.,10.)
    require(a["count"]==420 and b["count"]==b["repeated"]==210,"duplicate inflation")
    require(distinct([(1,0xfffffffe),(2,0xffffffff),(3,0),(4,1)],0,10)["skipped"]==0,
            "32 bit wrap")
    require(distinct([(1,1),(2,3),(3,2)],0,10)["reversed"]==1,"reverse ordering")
    require(window([1,2],0,9.999)["min_count"] is None,"short trial")
    # Disjoint whole-second buckets hide this drop. A sliding interval sees it.
    t = [i/40.+.005 for i in range(800) if not 365<=i<435]
    require(window(t,0,20)["min_count"]==330,"missed boundary burst")


def identity():
    # 12 s of explicitly simulated timestamp / ID values, no camera input.
    ids = list(range(504))
    positions = [i/42.+.001 for i in ids]
    view = dict(view="depth", ids=ids, times=[1000*x for x in positions],
                keys=["%08x-%016x-%08x"%(i,i*642512,3*i) for i in ids],
                start=2000., duration=12000., before=[[500.,500.5,100.50025,100.]]*8,
                after=[[15000.,15000.5,115.00025,100.]]*8,thread=False,stale=0,
                errors=0,mismatched=0)
    item = dict(trace=view,summary=dict(view="depth",frames=504,min10=window(positions,0,12)["min_count"]))
    trace = dict(begin=100., end=116., frequency_hz=27000000, rx=[],analysed=[],cuboid=[])
    for i,pos in zip(ids,positions):
        trace["rx"].append([102.+pos-.015,i,i*642512,3*i,24.,22.])
        trace["analysed"].append([102.+pos-.005,i])
    view["models"]=ids[12:192]
    trace["cuboid"]=trace["analysed"][12:192]
    trace["pose"]=trace["analysed"][218:252]
    view["poses"]=ids[218:252]
    result=score(item,trace)
    require(result["stages"]["browser_cuboid"]["count"]==180,"model draw count")
    require(result["stages"]["browser_pose"]["count"]==34 and
            result["stages"]["live_pose"]["count"]==34,"pose draw count")
    require(result["rx_to_animation_ms"]==[15.]*4 and result["server_to_animation_ms"]==[5.]*4,
            "bad clock attribution")
    for name in ("xyz","depth-xyz","full","depth-full"):
        cloud = deepcopy(item)
        cloud["trace"]["view"] = cloud["summary"]["view"] = name
        scene=name.split("-")[-1]
        draws=[[i,3050,3400 if scene=="xyz" else None] for i in ids]
        cloud["trace"]["cloud"]=dict(scene=scene,standalone="-" not in name,draws=draws)
        report=score(cloud,trace)
        require(report["stages"]["browser_cloud"]["count"]==504 and report["min_400"],
                "failed to count distinct nonempty clouds")
        for r in draws[90:270]:
            r[1]=0
        report=score(cloud,trace)
        require(report["stages"]["browser"]["count"]==504 and report["cloud"]["empty"]==180
                and report["stages"]["browser_cloud"]["count"]==324 and not report["min_300"],
                "empty cloud inflated frame rate")
        for fault in ("repeat","invent","layout","missing","untracked","mode","over","negative"):
            bad=deepcopy(cloud)
            v=bad["trace"]["cloud"]
            if fault=="repeat":
                v["draws"][19][0]-=1
            elif fault=="invent":
                v["draws"][19][1]=3401 if scene=="xyz" else 76801
            elif fault=="layout":
                v["standalone"]=not v["standalone"]
            elif fault=="missing":
                v["draws"].pop()
            elif fault=="untracked":
                del bad["trace"]["cloud"]
            elif fault=="mode":
                v["scene"]="invalid"
            elif fault=="over":
                v["draws"][19][2]=12793
            else:
                v["draws"][19][1]=-1
            try:
                score(bad,trace)
            except ValueError:
                continue
            raise AssertionError(name+" "+fault)
    print("PASS 4 cloud views, 180 blank frames not credited, 32 bad projections rejected")
    for key in ("mix","clock","repeat","late","foreign","unknown","false_count",
                "no_draw","invent","model_mismatch","hw_clock","bad_pose","ghost_pose",
                "both","lost_pose","instrumentation"):
        u, t = deepcopy(item),deepcopy(trace)
        if key=="mix":
            u["trace"]["keys"][7] = view["keys"][8]
        elif key=="clock":
            u["trace"]["before"][0][3] += .3
        elif key=="repeat":
            u["trace"]["ids"][25]=24
        elif key=="late":
            t["rx"][100][-1]=70.
        elif key=="foreign":
            t["rx"][151][3]=999
        elif key=="unknown":
            del t["analysed"][22]
        elif key=="no_draw":
            del u["trace"]["models"][3]
        elif key=="invent":
            u["trace"]["models"].append(430)
        elif key=="model_mismatch":
            t["cuboid"][4]=[105.,145]
        elif key=="bad_pose":
            t["pose"][4][0]+=.03
        elif key=="ghost_pose":
            u["trace"]["poses"].append(345)
        elif key=="both":
            t["pose"][:0]=t["cuboid"][1:2]
            u["trace"]["poses"].insert(0,t["cuboid"][1][1])
        elif key=="lost_pose":
            del u["trace"]["poses"][0]
        elif key=="instrumentation":
            del u["trace"]["poses"]
        elif key=="hw_clock":
            t["frequency_hz"]=54000000
        else:
            u["summary"]["frames"]+=1
        try:
            score(u,t)
        except ValueError:
            continue
        raise ValueError("false rate accepted "+key)


if __name__=="__main__":
    counts()
    identity()
    print("PASS 180 window oracles, wrap, gaps, 180 model and 34 pose draws, 16 bad receipts")
