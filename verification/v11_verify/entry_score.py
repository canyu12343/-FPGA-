"""Join labels only after every group in an acquisition comparison is sealed."""
from entry_predict import (np,get,store,sha,Path,require,argparse,acquire,intake,versions,
                           output,plan,pins,SIZE,METHODS)
from handling_score import target,table
from range_stream import fixture,generated,recipe as rangecases
from burst_stream import recipe as burstcases
from range_score import inspect,TARGET


def observation(series,index,i,cam):
    if series in ("Move1","Handle1"):return target(index,i,series=="Move1",cam)
    schedule=rangecases if series=="Range1" else burstcases
    tag,_,args=list(schedule(index))[i]
    with generated(tag,args) as key:
        center,size,_,_,_,empty=fixture.parameters(None,key)
    if empty or tag=="cut":return None
    z=int(center[2])
    require(z in TARGET,"range")
    truth=dict(center=center,size=size,
        center_range=float(np.linalg.norm(center-[cam["baseline_mm"]/2.,0.,0.])))
    return truth,z


def check_id(key,r):
    require((key["crc"],key["id"],key["tick"])==(r["crc"],r["seq"],str(r["tick"])),"crossed exposure")


def all_inputs(series,label,root,proof):
    locked=pins()
    data=[]
    for k in range(SIZE[series]):
        path=output(root,k,label)
        x=get(path)
        streams=intake(root,proof,k,series)
        require(locked==x["pins"] and x["identity"]==versions(streams) and x["generated"] and
                not x["physical"] and x["cam"]==proof["camera"],"source")
        order=[(g,blank,dst) for (g,blank),pairs in plan(series,k) for dst in pairs]
        for a,(g,blank,which) in zip(x["rows"],order,strict=True):
            require((a["group"],a["index"])==which and set(a["values"])==set(METHODS),"schedule")
            check_id(a["frame"],streams[which[0]][0][which[1]])
            for j,key in zip(blank,a["background"],strict=True):check_id(key,streams[g][0][j])
            for key,val in a["values"].items():
                if val.get("box"):
                    require(val["frame"]==a["frame"] and val["method"]==key and not val["verified"] and
                            not val["box"]["accuracy_verified"] and val["proof"]["cells"]>=4,"invalid proof")
        data.append((sha(path),x["rows"]))
    return data


def evaluate(series,label):
    root,_,proof=acquire(series)
    inputs=all_inputs(series,label,root,proof)
    rows=[]
    prep={}
    for _,records in inputs:
        for r in records:
            i,k=r["index"],r["group"]
            prep[(k,r["background"][-1]["crc"])]=r["processing"]
            obj=observation(series,k,i,proof["camera"])
            item=dict(group=k,index=i,z=obj[1] if obj else 0,positive=bool(obj))
            for key,val in r["values"].items():
                item[key]=inspect(val,*obj) if obj else dict(returned=bool(val.get("box")),
                        reason=val.get("reason"),ms=val["ms"])
            rows.append(item)
    summary=table(rows,series)
    for k in METHODS:
        a=summary[k]
        print(k,"med/p90/p95/max",a["err_percent"],"reasons",a["reasons"])
    times=np.percentile(list(prep.values()),(50,95),axis=0).round(4).tolist()
    print("setup med/p95",times)
    digest=store(root/("entry_score_"+label+".json"),dict(physical=False,development=True,
             source=[a for a,b in inputs],scorer=sha(Path(__file__)),setup_ms=times,
             report=summary,rows=rows),True)
    print("SCORED",digest)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    evaluate(**vars(p.parse_args()))
