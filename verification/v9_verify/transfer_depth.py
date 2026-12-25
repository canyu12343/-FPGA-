"""Apply the Python D96 Q6 path to the immutable camera TRAIN images only."""
from transfer_train import Path,ROOT,SIM,HERE as IMAGE,audit as load_images,sha,save,np,json,cv2,datetime
from object_gold import golden,hashes as kernels,check
from udp_contest_v9 import reliable
import argparse,gc,time,psutil,re
HERE=Path(__file__).resolve()


def hashes():
    return {**kernels(),**{p.relative_to(ROOT).as_posix():sha(p) for p in
            [HERE,IMAGE,ROOT/"software/host_pc/udp_contest_v9.py"]}}


def depth(dir,work,compute):
    check(work.resolve().parent==SIM and re.fullmatch(r"transfer_depth_\d{8}_\d{6}_\d{6}",work.name),"destination")
    src=load_images(dir)
    old=hashes()
    results={}
    for name,row in src["files"].items():
        out=work/name
        if compute:
            before=time.monotonic()
            gc.collect()
            while psutil.virtual_memory().available<1600*1024**2:
                if time.monotonic()-before>2700:raise RuntimeError("waiting for memory to run VGA reference")
                time.sleep(5)
            with np.load(dir/name,allow_pickle=False) as f:q,c=golden(f)
            with out.open("xb") as f:np.savez(f,q=q,conf=c)
        else:
            with np.load(out,allow_pickle=False) as f:
                check(set(f.files)=={"q","conf"},"output keys")
                q,c=f["q"],f["conf"]
        check(q.shape==c.shape==(480,640) and q.dtype=="<u2" and c.dtype=="u1","Q6 format")
        results[name]=dict(source=row["sha256"],result=sha(out),reliable=int(reliable(q,c).sum()))
        if compute and len(results)%12==0:print(datetime.now(),len(results),flush=True)
    check(hashes()==old and load_images(dir)==src and len(results)==120,"changed source")
    return dict(source=dir.name,images=sha(dir/"train.json"),train_only=True,physical=False,sources=old,files=results)


def audit(path):
    data=json.loads((path/"depth.json").read_bytes())
    check(depth(SIM/data["source"],path,False)==data,"changed reference results")
    return data


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    mode=cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--images",type=Path)
    mode.add_argument("--check",type=Path)
    args=cli.parse_args()
    cv2.setNumThreads(1)
    if args.check:
        d=args.check
    else:
        d=SIM/("transfer_depth_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        d.mkdir()
        print(d,flush=True)
        data=depth(args.images,d,True)
        save(d/"depth.json",data)
    audit(d)
    print("PASS Q6 transfer inputs",d,sha(d/"depth.json"))

