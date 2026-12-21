"""Read the metric TRAIN labels only after the full observation-only run commits."""
from score_regions import calculate
from spatial_predict import fingerprint,WORK,sha,get,store,require,Path,argparse


def run(tag):
    src=WORK/("spatial_"+tag+".json")
    dest=src.with_suffix(".scored.json")
    require(tag.isalnum() and not dest.exists(),"tag")
    a=get(src)
    require(fingerprint()==a["code"],"source changed")
    out=calculate(a,Path(__file__).with_name("spatial_predict.py"))
    print("option hit@0.5 hits_per_range any_of_4 returns_on_negative total_returned")
    for k,t in out.items():
        print(k,t["located"],[t[str(x)] for x in (500,1000,2000,3000)],t["any4"],t["negative"],t["returned"])
    print("SEALED",store(dest,dict(source=sha(src),score=out,scorer=sha(Path(__file__))),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("tag")
    run(p.parse_args().tag)
