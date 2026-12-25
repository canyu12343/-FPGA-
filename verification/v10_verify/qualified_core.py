"""Rebuild the tested core inputs without launching PDS or requiring old caches."""
from core_certificate import (Path,sha,hash_text,ROOT,BASE,OUT,sys,read,require,
                              re,inputs,certificate,json)
PROFILE=Path(__file__).with_name("qualified_octet.json")
PIN="39a54cdf60e01786acfb05320c5c5966a90d9048f7602e55ca0871e9a0f7c463"

def config():
    require(sha(PROFILE)==PIN,"unexpected delivery profile")
    c=json.loads(PROFILE.read_bytes())
    require(c["core_only"] and not c["board"] and c["physical_fps"] is None,"scope")
    require(hash_text(json.dumps(c["recipe"],sort_keys=True))==c["recipe_hash"],"unbound recipe")
    return c

def staged(run):
    require(re.fullmatch(r"\d{8}_\d{6}_\d{3}",run),"stage name")
    d=BASE/run
    c=config()
    ref=c["recipe"]
    meta=json.loads((d/"strategy.json").read_bytes())
    require(meta["run"]==run and meta["period_ps"]==ref["period_ps"] and meta["design"]==ref["design"] and
            meta["grid"] and meta["curve"] and meta["fanout"]==ref["fanout"] and
            not any(meta.get(key,False) for key in ("vertical","local_banks","remap_store")),"strategy changed")
    use=inputs(d)
    require(use["build_normalized"]==ref["normalized_build"],"command sequence")
    require(all(use[k]==v for k,v in ref["files"].items()) and len(ref["files"])==26,"RTL drift")
    code=(d/"src/production_config_v7.json").read_bytes()
    require(dict(json.loads(code),FB_MODE_II2=0)==ref["configuration"],"config discrepancy")
    expected=[f"set cfg({k}) {v}" for k,v in json.loads(code).items()]
    require(expected==read(d/"src/production_config.tcl").splitlines(),"Tcl discrepancy")
    base=d/"src/pds_championship/championship_v5.fdc"
    require(sha(base)=="c697a5a152ddb9a2dd351865e5ccd73ad6a458d976d00c8f3996ad216eda10db","constraint change")
    print("PASS 26 core build inputs, configuration, timing constraints and Tcl. Stage only:",d)

def full():
    ref=config()
    ids=[s["run"] for s in ref["results"]]
    now=certificate(ids,"A3_20261221_110713_673")
    body=json.dumps(now,sort_keys=True,indent=2).encode()+b"\n"
    archive=OUT/f"core_{ref['recipe_hash'][:16]}.json"
    require(now["accepted"] and sha(archive)==ref["sha256"] and archive.read_bytes()==body,"certificate changed")
    for before,after in zip(ref["results"],now["checks"],strict=True):
        require(before=={k:after[k] for k in before},"summary changed")
    print("PASS raw PDS and replay evidence, minimum routed MHz",now["minimum_mhz"])

if __name__=="__main__":
    if len(sys.argv)==1:full()
    else:staged(sys.argv[1])
