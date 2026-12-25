"""Check the proposed E98 wire bit against prior simulated packets, no real captures."""
from sector_predict import SETS,source,path,sha,get,require,np,Path,store,WORK
import argparse


def audit(tag):
    require(tag.isalnum(),"tag")
    out=WORK/("support_contract_"+tag+".json")
    require(not out.exists(),"new receipt required")
    checks={}
    for name,(n,m) in SETS.items():
        bits=np.zeros(256,np.int64)
        total=zero=invalid=0
        pins={}
        for i in range(n):
            d=path(name)/("group_%02d"%i)
            p=d/"summary.json"
            v=get(p)
            require(v["inputs"]["generated_in_memory"] and not v["inputs"]["physically_captured"]
                    and len(v["frames"])==m and v["k"]==i,"not development")
            pins[str(i)]=sha(p)
            for r in v["frames"]:
                a=source(d,r)
                c=a["conf"]
                q=a["disp_q"]
                require(np.all((q<6144)|(q==65535)),"illegal code")
                require(np.array_equal(c&1,q!=65535),"original median flag not recoverable")
                bits+=np.bincount(c.ravel(),minlength=256)
                total+=q.size
                zero+=int(np.count_nonzero(q==0))
                invalid+=int(np.count_nonzero(q==65535))
        require(total==640*480*n*m,"sample count")
        print(name,total,invalid,zero,int(np.count_nonzero(bits)),flush=True)
        checks[name]=dict(total=total,zero=zero,invalid=invalid,histogram=bits.tolist(),pins=pins)
    print("PASS",store(out,dict(script=sha(Path(__file__)),development=True,checks=checks),True))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("tag")
    audit(parser.parse_args().tag)
