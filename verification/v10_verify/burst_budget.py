"""Measure missing-block patterns on captured sequence numbers. No image reconstruction.

The XOR column is an optimistic bound for an extra, perfectly delivered
parity stream. It does not change the traffic schedule, repair a receipt,
or imply a pass. An OSC9 camera ID skip cannot be attributed to the NIC
from these data alone, and is counted as an unobserved frame.
"""
from collections import Counter
from pathlib import Path
from itertools import groupby
from math import ceil
import json, hashlib, struct, statistics, re, sys
ROOT=Path(__file__).resolve().parents[2]
STEP=1600
REC=struct.Struct("<dIH")
BANDS=(16,32,40,64,80,96,100,128,160)
def check(ok,why):
    if not ok:raise ValueError(why)
def sha(raw):return hashlib.sha256(raw).hexdigest()
def extract(d,stage):
    raw=(d/"trace.bin").read_bytes()
    data=json.loads((d/"info.json").read_bytes())
    check(len(raw)==REC.size*data["packets"] and sha(raw)==data["content_sha"]
        and not data["invalid"] and data["profile"]==("bench" if stage else "osc9"),"trace")
    tlast=0
    mark=None
    result={}
    for t,j,k in REC.iter_unpack(raw):
        check(k<STEP and t>=tlast,"sequence or time")
        tlast=t
        if stage:
            if j>>24!=stage:continue
            j&=0xffffff
        if j!=mark:
            if mark is not None:check(0<(j-mark)&0xffffffff<1000,"reset or reordered frames")
            mark=j
            check(j not in result,"noncontiguous frame")
            result[j]=bytearray(STEP)
        check(not result[j][k],"duplicate")
        result[j][k]=1
    check(len(result)>=3,"short capture")
    if stage:
        x=json.loads((d.parent/("balance_"+d.name[6:]+".json")).read_bytes())
        y=x["intervals"][stage-1]
        check(x["udp"]==data["content_sha"] and y["stage"]==stage and
              sum(sum(s) for s in result.values())==y["received"],"missing balance")
        ids=range(y["sent"]//STEP)
        missing_set=[result.get(k,bytearray(STEP)) for k in ids]
        check(sum(all(row) for row in missing_set)==y["complete"],"group count")
    else:
        # Both edge frames are reported separately, never guessed complete.
        first=next(iter(result))
        end=next(reversed(result))
        n=(end-first)&0xffffffff
        check(2<=n<=20000,"frame jump")
        missing_set=[result.get((first+k)&0xffffffff,bytearray(STEP)) for k in range(1,n)]
    return data,missing_set,[sum(next(iter(result.values()))),sum(next(reversed(result.values())))]
def summary(frames):
    n=len(frames)
    complete=empty=absent=bad_last=0
    burst=Counter()
    parity=Counter()
    upper=Counter()
    earliest=[]
    for row in frames:
        check(len(row)==STEP,"group length")
        if all(row):
            complete+=1
            continue
        needed=[i for i,v in enumerate(row) if not v]
        absent+=len(needed)
        bad_last+=int(not row[-1])
        if len(needed)==STEP:
            empty+=1
            continue
        runs=[sum(1 for _ in g) for k,g in groupby(row) if not k]
        burst.update(runs)
        earliest.append((len(needed),len(runs),max(runs)))
        for w in BANDS:
            # Allocate w packets evenly across the frame. A single XOR can
            # replace at most one erased block per stripe. Protect the final
            # certificate separately (conservative option excludes it).
            if len(needed)<=w and len({j%w for j in needed})==len(needed):
                upper[w]+=1
                parity[w]+=int(bool(row[-1]))
    lens=sorted(burst.elements())
    return dict(groups=n,whole_by_packet_count=complete,unseen=empty,missing_slots=absent,
                partially_seen=len(earliest),missing_last=bad_last,
                partial_missing=absent-empty*STEP,spans=len(lens),span_p50=statistics.median(lens) if lens else 0,
                span_p95=lens[ceil(.95*len(lens))-1] if lens else 0,max_span=max(lens,default=0),
                largest_partial_groups=sorted(earliest,reverse=True)[:6],budget=[dict(stripes=w,extra_percent=w/16.,
                  stored_bytes=w*1344,ideal_extra=upper[w],must_receive_terminal_extra=parity[w],
                  perfect_upper_pct=(complete+upper[w])*100/n) for w in BANDS])
def main(d,stage):
    check(d.parent.parent==ROOT/"board_test_kit/results_v10" and d.parent.name.startswith("wired_")
          and re.fullmatch(r"trace_[a-z0-9_]+",d.name) and 0<=stage<=6,"scope")
    info,frames,ends=extract(d,stage)
    stats=summary(frames)
    result=dict(stage=stage,real_video=not stage,valid_frames_verified=False,camera_rate_verified=False,
           optimistic_pattern_replay=True,possible_extra_loss_not_modeled=True,
           trace=info["content_sha"],first_and_last_seen=ends,program=sha(Path(__file__).read_bytes()),stats=stats)
    output=d/("burst_"+str(stage)+".json")
    data=json.dumps(result,sort_keys=True,indent=2).encode()
    if not output.exists():
        with output.open("xb") as f:f.write(data)
    check(output.read_bytes()==data,"archive mismatch")
    print({k:v for k,v in stats.items() if k!="budget"})
    print([(q["stripes"],q["ideal_extra"],round(q["perfect_upper_pct"],3)) for q in stats["budget"]])
def test():
    def frame(*dropped):
        row=bytearray([1])*STEP
        for k in dropped:row[k]=0
        return row
    row=summary([frame(),frame(0,1,2),frame(0,16),frame(1599),bytearray(STEP)])
    check(row["whole_by_packet_count"]==1 and row["spans"]==4 and row["missing_last"]==2 and
          row["missing_slots"]==1606 and row["unseen"]==1 and row["max_span"]==3,"spans")
    a,b=row["budget"][:2]
    check(a["ideal_extra"]==2 and a["must_receive_terminal_extra"]==1 and b["ideal_extra"]==3,"XOR")
    print("PASS span boundaries, unseen IDs, terminal loss, stripe collisions")
if __name__=="__main__":
    if sys.argv[1:]==["--test"]:test()
    else:main(Path(sys.argv[1]).resolve(),int(sys.argv[2]))

