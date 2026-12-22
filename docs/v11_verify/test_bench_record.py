"""Association, skipped work, replacement and provenance tests. No device access."""
from collections import Counter
from verified_predict import (get,require,folder,m,cv2,native,table_native,rad,source,
    load,verified,pins,sha)
from geometry_v11 import bench_record as record,bench_continuity as bc


def fail(fn):
    try:fn()
    except m.NUMERIC:return
    raise AssertionError("expected rejection")


def ledger():
    stats=Counter()
    code=pins()
    for n,total in (("Handle1",28),("Move1",8)):
        root=folder(n)
        for k in range(total):
            part=root/("group_%02d"%k)
            obj=get(part/"verified_A.json")
            require(obj["pins"]==code and obj["input"]==sha(part/"summary.json") and
                not obj["physical"] and obj["development"],"development seals")
            last=obj["empty"]
            for row in obj["rows"]:
                v=row["v"]
                if v.get("box"):
                    a=dict(v,pose_source=v["source_frame"],associated_frame=last,desk_engine=record.ENGINE,
                           verified_cells=v["depth_proof"]["cells"])
                    require(record.valid(a),"invalid approval")
                    y={k:v[k] for k in ("frame","solid","empty")}
                    y["verified_cells"]=a["verified_cells"]
                    record.copy_to(y,a)
                    require(record.valid(y),"missing receipt")
                    for fault in (dict(verified_cells=0),dict(associated=False),dict(associated_frame=v["frame"]),
                        dict(accuracy_verified=True),dict(inherited_dimensions=True),dict(route="held"),
                        dict(pose_source=v["empty"]),dict(depth_proof={}),dict(desk_engine="other"),
                        dict(associated_frame=dict(last,crc=last["crc"],epoch=last["epoch"]+1))):
                        require(not record.valid(dict(y,**fault)),"accepted foreign proof")
                    stats[a["depth_proof"].get("basis","native")]+=1
                last=v["frame"]
    require(len(stats)==3,"missing branch")
    print("PASS proof classes",dict(stats))


def session():
    require(native.attach() and table_native.attach() and rad.attach(),"kernels")
    cv2.setNumThreads(1)
    root=folder("Handle1")
    geom,proof,short=source(root)
    frames,desk=load(root,geom,proof,short,0)
    engine=verified.Session(desk,geom)
    first=record.measure(engine,frames[15])
    require(first["reason"]=="confirm_target" and not first["box"],"single")
    again=record.measure(engine,frames[16])
    require(record.valid(again),"missing confirmation")
    skip=record.measure(engine,frames[19])
    require(record.valid(skip) and skip["route"] in ("cold","pose_reset"),"predicted across gap")
    fail(lambda:record.measure(engine,frames[19]))
    require(engine.motion is None and engine.association.points is None,"duplicate retained track")
    reset=record.measure(engine,frames[21])
    require(not reset["box"] and reset["reason"]=="confirm_target","duplicate bridge")
    require(record.valid(record.measure(engine,frames[22])),"failed fresh restart")
    changed=record.measure(engine,frames[40])
    require(not changed.get("box"),"jump assigned old ID")
    gone=record.measure(engine,frames[41])
    require(not gone.get("box"),"missing item")
    def restamp(f,i):
        base=frames[41]
        return dict(f,frame_id=base["frame_id"]+i,
            certificate=dict(f["certificate"],tick=base["certificate"]["tick"]+899517*i))
    require(not record.measure(engine,restamp(frames[40],1))["box"],"premature replacement")
    new=record.measure(engine,restamp(frames[40],2))
    require(record.valid(new) and not bc.compatible(bc.image_points(again["box"],desk.cam),
        bc.image_points(new["box"],desk.cam)),"old geometry returned")
    fail(lambda:engine.read(dict(restamp(frames[40],3),generation=frames[40]["generation"]+1)))
    require(engine.closed and engine.motion is None and engine.association.points is None,"reused profile")
    fail(lambda:engine.read(restamp(frames[40],4)))
    print("PASS fresh association, gap, duplicate, withdrawal, new parcel, revision")


if __name__=="__main__":
    ledger()
    session()
