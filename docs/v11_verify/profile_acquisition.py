"""Analyze latency of an entire first acquisition, on synthetic RTL inputs only."""
import cProfile,pstats,io
from handling_predict import (restore,folder,source,get,require,cv2,np,argparse,m,cold,
                             fs,coupled,reference,native,table_native)


def profile(series,groups):
    cv2.setNumThreads(1)
    require(native.attach() and table_native.attach(),"kernels")
    root=folder(series)
    geom,proof,short=source(root)
    cam=m.camera(geom)
    sample=[]
    for i in groups:
        g=root/("group_%02d"%i)
        meta=get(g/"summary.json")
        require(meta["inputs"]==proof,"source")
        stack=[restore(g,r,geom) for r in meta["frames"][:(2 if short else 16)]]
        back=tuple(x.astype("f") for x in m.planes(stack[0])[:2]) if short else fs.prepare(stack[:8],geom)
        sample.append((stack[-1],back))
    for method in ("cold","fixed"):
        prof=cProfile.Profile()
        for f,back in sample:
            cv2.setRNGSeed(472)
            np.random.seed(472)
            prof.enable()
            try:
                if method=="cold":x=cold.review(f,geom)
                else:
                    data=m.planes(f)
                    value,bundle=reference.solve(data,cam,back)
                    x=coupled.prepare(value,data,cam)
            except m.NUMERIC as exc:x=dict(reason=str(exc)[:64])
            finally:prof.disable()
            print(method,"resolved" if x.get("box") else x.get("reason"))
        for key in ("cumtime","tottime"):
            stream=io.StringIO()
            pstats.Stats(prof,stream=stream).strip_dirs().sort_stats(key).print_stats(26)
            print(stream.getvalue(),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("--groups",nargs="+",type=int,required=True)
    profile(**vars(p.parse_args()))
