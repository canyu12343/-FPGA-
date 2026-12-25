"""Profile only the CPU geometry of the 12 stored TRAIN frames from RTL."""
from train_io import SIM,catalog,image,require,stamp,Path
from position_refit_v10 import review
from time import perf_counter
from cProfile import Profile
import pstats

def run():
    all_frames,meta=catalog()
    subset=[k for k,r in meta.items() if r["key"][0]=="wire"]
    require(len(subset)==12,"wrong rotation")
    def probe(k):return review(*image(all_frames[k]["raw"]),all_frames[k]["cal"])
    probe(subset[0])
    folder=SIM/("profile_runtime_"+stamp())
    folder.mkdir()
    print(folder,flush=True)
    meter=Profile()
    for k in subset:
        t=perf_counter()
        p,s,rec=meter.runcall(probe,k)
        print(k,p["route"],s["state"],round(perf_counter()-t,3),flush=True)
    with (folder/"statistics.txt").open("x") as f:
        stats=pstats.Stats(meter,stream=f).strip_dirs()
        stats.sort_stats("cumulative").print_stats(50)
        stats.sort_stats("tottime").print_stats(30)
if __name__=="__main__":run()

