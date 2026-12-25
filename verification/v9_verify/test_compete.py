"""Independent development replay for the same-row dispute rule.

The previous detector has an immutable 732-record development receipt.
Only disputed candidates can change. Recompute them from their original
four arrays. Check all other stored outputs are byte-equivalent, without
calling any geometric scorer until the output index has been written.
"""
from sample_support import (ROOT,SIM,OUT,PIN,Path,check,sha,signature,np,cv2,json,
    infer,inputs,controls,scene,accuracy,parent,observations,datetime,save,re,argparse)
from quality_bank import raster
from surface_compete_v9 import METHOD,applies,select,valid_proof,locate,prior_proof
from camera_eval import location
import copy,collections
HERE=Path(__file__).resolve()


def hashes():
    return {**inputs(),**{p.relative_to(ROOT).as_posix():sha(p) for p in (
        HERE,ROOT/"software/host_pc/surface_compete_v9.py",HERE.with_name("sample_support.py"))}}


def clean(v):
    return {k:r for k,r in v.items() if k!="ms"}


def mutations(hit):
    check(valid_proof(hit),"invalid selection")
    def bad(path,value):
        v=copy.deepcopy(hit)
        a=v
        for k in path[:-1]:a=a[k]
        a[path[-1]]=value
        check(not valid_proof(v),"accepted "+str(path))
    for k,v in (("rows",0),("width",0),("height",0),("offset",0),
                ("scatter",-1),("rise",float("inf")),("status","spoofed")):
        bad(["row_test","stats",k],v)
    bad(["row_test","picked"],"unknown")
    if hit["row_test"]["picked"]=="separate":
        bad(["row_test","previous"],hit["box"])
        bad(["pose_filter"],False)
        bad(["occupied"],1)
        bad(["row_test","stats","rise"],96.)
    else:
        v=copy.deepcopy(hit)
        v.pop("row_test")
        check(not valid_proof(v),"missing ambiguity evidence")


def replay():
    env=hashes()
    bank,src=parent(PIN)
    previous={}
    candidates=set()
    for name,a in src["files"].items():
        path=bank/name
        check(sha(path)==a["sha256"],"changed input")
        r=json.loads(path.read_bytes())["final"]
        if r["found"]:check(prior_proof(r),"invalid previous result")
        if applies(r):
            candidates.add(name)
        else:
            check(select(r,None,None,None,None) is r,"unexpected recomputation")
            if r["found"]:check(valid_proof(r),"invalid passthrough")
        previous[name]=r
    out={}
    for item,_ in observations():
        name="legacy_%s_%d.json"%(item["group"],item["index"])
        if name not in candidates:continue
        images=raster(item)
        cam=item["cam"]
        l,r,q,c=images
        check(signature(images)==src["files"][name]["input"],"raster changed")
        a=select(previous[name],q,c,cam,(l,r))
        b=locate(q,c,cam,(l,r))
        check(clean(a)==clean(b),"fresh detector differs")
        mutations(b)
        out[name]=clean(b)
        check(signature(images)==src["files"][name]["input"],"input mutated")
    check(set(out)==candidates and len(previous)==732 and hashes()==env,"incomplete")
    return dict(method=METHOD,predictions=out,inputs=env,train_only=True,blind=False,physical=False,
                records=len(previous),unchanged_path=len(previous)-len(out))


def score(path):
    a=json.loads(path.read_bytes())
    report=json.loads(PIN.read_bytes())
    records={f'{r["scope"]}_{r["group"]}_{r["index"]}.json':r for r in report["rows"]}
    env=controls()
    results={}
    modified={}
    def count(case,goal):
        t=results.setdefault(case,dict(positive=0,flat=0,before=0,after=0,old_flat=0,new_flat=0))
        positive=goal["raised"]
        t["positive" if positive else "flat"]+=1
        prev=goal["final"]["scores"]
        t["before" if positive else "old_flat"]+=int(prev["localized" if positive else "found"])
        return t
    for name,r in records.items():
        stats=count(r["scope"],r)
        s=r["final"]["scores"]
        if name in a["predictions"]:
            new=a["predictions"][name]
            g,i=r["group"],r["index"]
            item=env["legacy"][g,i]
            images=raster(item)
            shape=images[2].shape
            z,ref=scene(dict(key=["legacy",g,i],shape=shape),env)
            check(ref is not None,"control")
            before=r["final"]["prediction"]
            score0=location(before,*ref[1][-2:])
            check(score0["localized"]==s["localized"],"score changed")
            s=location(new,*ref[1][-2:])
            clouds=[]
            for v in (before,new):
                vertices,level=infer(images,item["cam"],v)
                clouds.append(accuracy(vertices[level==4],ref,shape[1]))
            modified[name]=dict(before=score0,after=s,clouds=clouds)
        if r["raised"]:stats["after"]+=int(s["localized"])
        else:stats["new_flat"]+=int(s["found"])
    check(len(records)==732 and all(m["after"]>=m["before"] and not m["new_flat"] for m in results.values()),
          "regressed")
    check(all(v["after"]["localized"] for v in modified.values()),"lost accepted primary")
    return dict(source=sha(path),groups=results,disputed=modified,development=True,held_out=False)


def main():
    cv2.setNumThreads(1)
    ap=argparse.ArgumentParser()
    ap.add_argument("--check",type=Path)
    args=ap.parse_args()
    if args.check:
        out=args.check.resolve()
        check(out.parent==OUT and re.fullmatch(r"row_vote_\d{8}_\d{6}_\d{6}\.json",out.name),"receipt")
        folder=SIM/out.stem
    else:
        folder=SIM/("row_vote_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        out=OUT/(folder.name+".json")
    print(folder,flush=True)
    data=replay()
    path=folder/"predictions.json"
    if not args.check:save(path,data)
    check(data==json.loads(path.read_bytes()),"changed selection")
    r=score(path)
    if not args.check:save(out,r)
    check(json.loads(out.read_bytes())==r,"changed receipt")
    print(r["groups"],flush=True)
    print("PASS",out,sha(out))


if __name__=="__main__":main()
