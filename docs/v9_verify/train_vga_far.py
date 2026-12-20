"""Rendering only. A paired negative control is a flat print of the same footprint.

Ten TRAIN aspect ratios, long extent 150 mm, no real data, holdout or pose supplied
to a solver. Camera is a nominal VGA profile. These are not field calibration files.
"""
from datetime import datetime
import dev_cache as cache
from dev_cache import ctl,np,sha,save
from pathlib import Path


def sources():
    x=cache.sources("photo")
    x[Path(__file__).resolve().relative_to(ctl.ROOT).as_posix()]=sha(Path(__file__))
    return x


def run():
    base=cache.CACHE.parent/("far_vga_train_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    base.mkdir(exist_ok=False)
    print(base,flush=True)
    hashes=sources()
    rows=[]
    for scene,dims,yaw in ctl.shapes():
        for pitch in (23.5,65.):
            for z in (2000,3000):
                for raised in (True,False):
                    box=dims.copy()
                    if not raised:box[2]=0.
                    (l,r,q,cam),diag=ctl.render(box,z,pitch,yaw,size="480",appearance="paper",variant="matcher")
                    path=base/("view_%03d.npz"%len(rows))
                    np.savez(path,left=l,right=r,q=q,conf=cam["conf_u8"])
                    info=dict(z=z,truth=box.tolist(),pitch=pitch,yaw=yaw,scene=scene,raised=raised,**diag)
                    rows.append(dict(file=path.name,sha256=sha(path),info=info,
                                     cam={k:float(v) for k,v in cam.items() if k!="conf_u8"}))
        print(datetime.now(),len(rows),flush=True)
    if len(rows)!=80 or hashes!=sources():raise RuntimeError("incomplete or changed")
    save(base/"manifest.json",dict(only_train=True,source=hashes,rows=rows))
    print("PASS",len(rows),sha(base/"manifest.json"))


if __name__=="__main__":run()
