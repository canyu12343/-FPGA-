"""Synthetic view, temporal and depth changes on a fixed stereo rig."""
from pathlib import Path
from tempfile import TemporaryDirectory
from test_field_support import case,np,cv2,require,m
from geometry_v11 import field_reference as reference
import field_registration as record


def run():
    cv2.setNumThreads(1)
    f,cam=case(416.,15.,roll=1.)
    rng=np.random.default_rng(489)
    for key in ("raw_left","raw_right"):
        texture=cv2.resize(rng.integers(30,220,(120,160),dtype="u1"),(640,480),
                           interpolation=cv2.INTER_CUBIC)
        for eye in f:eye[key][:]=texture
    ref=reference.Reference(f,cam)
    g=[q.copy() for q in f]
    for frame in g:
        for key in ("raw_left","raw_right"):
            eye=frame[key]
            eye[:]=np.rint(.84*eye+12.).astype("u1")
            eye[156:312,215:388]=120
    _,proof=ref.check(g,cam)
    require(proof["ok"] and len(proof["halves"])==2,"static background")
    def rejected(frames,camera):
        try:ref.check(frames,camera)
        except m.NUMERIC:return
        raise AssertionError("uncorroborated reference")
    rejected(g,dict(cam,fx=cam["fx"]+1))
    moved=[a.copy() for a in g]
    for a in moved:a["raw_right"][:]=np.roll(a["raw_right"],5,axis=1)
    rejected(moved,cam)
    # Same Q6 angle in both bursts cannot authorize an optical mismatch.
    aligned=record.select({"ref":ref},g,cam)
    different=record.select({"ref":ref},moved,cam)
    require(aligned["matched"]=="ref" and different["matched"] is None and
            aligned["native_floor"]==different["native_floor"],"pose notes cannot override raw pixels")
    other=reference.Reference(moved,cam)
    pairs=record.reference_pairs({"ref":ref,"second":other})
    require(len(pairs)==1 and not pairs[0]["ok"] and
            pairs[0]["eyes"][0]["ok"] and not pairs[0]["eyes"][1]["ok"],"one-eye shift")
    with TemporaryDirectory() as temp:
        dest=Path(temp)/"registration.json"
        report=dict(eligible_development=2,accepted=1,rows={"g":aligned,"bad":different},
                    reference_floors={"ref":ref.floor[2],"second":other.floor[2]},reference_pairs=pairs)
        signature=record.store(dest,report)
        record.write_summary(dest,report,signature)
        text=dest.with_suffix(".md").read_text(encoding="utf8")
        require(signature in text and "独立估计地面" in text and "ref" in text,"diagnostic report")
    moved=[a.copy() for a in g]
    moved[3]["raw_right"][100:190,100:170]=245
    rejected(moved,cam)
    for a in g[4:]:a["disp_q"].fill(80*64)
    rejected(g,cam)
    blank=np.full((480,640),20,"u1")
    e=reference.features(blank)
    require(not reference.match(e,e)["ok"],"featureless support")
    print("PASS fixed support, partial occlusion, illumination, sparse, moved and inconsistent reference")


if __name__=="__main__":run()
