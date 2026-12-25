"""Full paired replay with the previous raw results, including all negative examples."""
from surface_trial import validate,hashes as baseline
from surface_bank import *
from contest_record_v9 import dump
import argparse,importlib
HERE=Path(__file__).resolve()
FIRST=ROOT/"verification/board_test_kit/results_v9/surface_null_20261220_192402_153554.json"
HASH="604b93621d5f46110b8f9b9726b3146b65db13d8d6e9fe39deb9dd19c99949b7"
ALLOWED=("surface_select_v9","surface_realtime_v9","surface_sparse_v9","surface_cluster_v9")


def hashes(module):
    extra=["surface_select_v9",module.__name__]+list(getattr(module,"EXTRA",[]))
    files=[HERE,*[ROOT/"software/host_pc"/(k+".py") for k in extra]]
    return {**baseline(),**{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def run(name,previous=None):
    check(name in ALLOWED,"unknown method")
    module=importlib.import_module(name)
    before=hashes(module)
    check(sha(FIRST)==HASH,"different baseline")
    frozen=json.loads(FIRST.read_bytes())
    check(frozen["sources"]==baseline(),"baseline source change")
    rows=[]
    for data,saved in zip(views(),frozen["rows"],strict=True):
        scope,g,i,z,pair,cam,ref=data
        check((scope,g,i,z,ref is not None,signature(pair))==tuple(saved[k] for k in (
                         "scope","group","index","z","raised","source")),"changed input")
        if previous is None:pred=json.loads(dump(module.locate(*pair[2:],cam,pair[:2])))
        else:pred=previous[len(rows)]["new"]["prediction"]
        validate(pred,cam,pair[0].shape)
        if pred["found"]:check(module.valid_proof(pred),"unverified detector")
        check(signature(pair)==saved["source"],"mutated input")
        row={k:x for k,x in saved.items() if k!="candidate"}
        row["new"]=dict(prediction=pred,scores=score_one(pred,ref))
        rows.append(row)
        if previous is None and (len(rows)-12)%80==0:print(datetime.now(),len(rows),flush=True)
    check(len(rows)==492 and hashes(module)==before,"changed comparison")
    return dict(train_only=True,field_verified=False,method=module.METHOD,module=name,baseline=HASH,sources=before,
                rows=rows,summary=breakdown(rows,("first","new")))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    mode=cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check",type=Path)
    mode.add_argument("--module",choices=ALLOWED)
    args=cli.parse_args()
    cv2.setNumThreads(1)
    if args.check:
        path=args.check
        a=json.loads(path.read_bytes())
        check(a==run(a["module"],a["rows"]),"different scores")
    else:
        path=OUT/("surface_"+args.module+"_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(path,flush=True)
        a=run(args.module)
        save(path,a)
    print("PASS",path,sha(path))
    for group in ("wire.all","transfer.all","legacy.all","legacy.white","legacy.far_vga"):
        m=a["summary"][group]["new"]
        print(group,*(m[k] for k in ("localized","n","flat_found","flat","p50_p90_mm","p50_p90_ms")))
