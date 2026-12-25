"""An offline rendering of every TRAIN OSC9 RTL frame, including refusals.

The identity frame cannot obtain a metric live action. This teaching fixture
binds separately archived synthetic camera parameters only in this scorer.
"""
from object_wire import inputs,decode,VIEWS,record,check,Path,np,json,SIM,ROOT,OUT,sha
from camera_eval import cv2
from contest_record_v9 import dump
from contest_view_v9 import PointView,Dashboard
from raw_surface_v9 import masks,vertices,ply,samples,NMIN,VERSION
from surface_bank import signature
from types import SimpleNamespace
import argparse,zipfile,hashlib,zlib

WIRE=OUT/"objects_20261220_190040_397456.json"
OPTICAL=OUT/"optical_meter_20261220_204543_448937.json"
HERE=Path(__file__).resolve()
STEM="OSC9_TRAIN_visible_points"
PACKAGE=OUT/(STEM+".zip")
SCREEN=OUT/(STEM+".png")
PREVIEW=("white",0)


def make():
    source=json.loads(WIRE.read_bytes())
    root=SIM/source["run"]
    check(source==record(root) and WIRE.stem==root.name,"source changed")
    fits=json.loads(OPTICAL.read_bytes())
    bank=SIM/fits["folder"]
    check(fits["index"]==sha(bank/"index.json") and fits["train_only"] and not fits["field_verified"],"training proof")
    index=json.loads((bank/"index.json").read_bytes())
    rows={(r["group"],r["index"]):r for r in fits["rows"] if r["scope"]=="wire"}
    roster=inputs()
    results=[]
    files={}
    for g,ids in VIEWS.items():
        for i,f in zip(ids,decode(root/g,roster,g),strict=True):
            item=roster[g,i]
            row=rows[g,i]
            name=f"wire_{g}_{i}.json"
            v=index["files"][name]
            raw=(root/g/f"core_{f['frame_id']}.raw").read_bytes()
            cam=dict(item["cam"])
            data=tuple(f[k] for k in ("left","right","disp_q","conf"))
            check(not f["calib_id"] and v["sha256"]==sha(bank/name) and v["input"]==row["input"]==signature(data)
                  and zlib.crc32(raw)==f["crc32"],"wrong raster")
            loc=json.loads((bank/name).read_bytes())["final"]
            prefix=f"{g}_{i:03}/"
            files[prefix+"input.raw"]=raw
            meta=dict(folder=prefix,group=g,index=i,id=f["frame_id"],calibration_id=f["calib_id"],camera=cam,
                      source=v["input"],located=loc["found"],prior_fitted=bool(row["prior"]),exported=False,
                      samples=0,field_verified=False)
            results.append(meta)
            if not loc["found"]:continue
            try:samples(f,loc,cam)
            except ValueError as e:check(str(e)=="surface_frame_identity","wrong error")
            else:raise AssertionError("identity frame entered live mode")
            region,choices=masks(*data,cam,loc)
            points=vertices(f["left"],f["disp_q"],f["conf"],cam,region,choices["confirmed"])
            meta.update(samples=len(points),stages={k:int(a.sum()) for k,a in choices.items()})
            if len(points)<NMIN:continue
            meta.update(exported=True)
            files[prefix+"visible.ply"]=ply(points)
            # No calibration mutation. The raw frame remains an identity frame.
            def check_points(src,profile):
                check(src is f and profile==cam,"fixture origin")
                return points
            view=PointView()
            view.focus_samples(points,cam)
            ui=view.draw(f,Dashboard(cam),step=1,simulation=True,observed=SimpleNamespace(check=check_points))
            success,b=cv2.imencode(".png",ui)
            check(success,"image encoding")
            files[prefix+"station.png"]=b.tobytes()
    check(len(results)==12 and len(rows)==12,"all frames required")
    files["README.md"]=("""# PG200 单帧局部前景回放

本包保留 12 个开发视图，包括拒绝结果。输入是按训练形状比例生成的双目图像，经过整机 RTL 仿真和 OSC9 报文校验。原校正号为零。现场界面会关闭毫米坐标，这里只在离线评估中用生成图像的相机模型演示反投影。没有自家新实拍数据。

- input.raw 按 640 × 480 行优先保留所有原始 7 字节像素。字段定义见 manifest.json。
- station.png 是点云窗口的离屏渲染。离线测试字样保留在画面中。
- visible.ply 是单帧候选前景点。用 CloudCompare 或 MeshLab 打开。单位 mm，X 向右、Y 向下、Z 向前。每个点保留原像素行列、灰度、视差码和置信字节。
- 没有视差支撑的区域保持空缺。有些点可能属于桌面或背景，尤其在薄边、白盒和远距离。这里不输出尺寸、推断表面或体积。无可信目标或者剩余点不足 32 个时不写 PLY。
""").encode("utf8")
    scripts=[HERE,ROOT/"software/host_pc/raw_surface_v9.py",ROOT/"software/host_pc/contest_view_v9.py",HERE.with_name("object_wire.py")]
    report=dict(scope="training_simulation_only",version=VERSION,physical=False,wire=sha(WIRE),location=sha(OPTICAL),
                sources={s.relative_to(ROOT).as_posix():sha(s) for s in scripts},views=results,bytes_per_pixel=7,
                files={k:hashlib.sha256(t).hexdigest() for k,t in files.items()})
    from udp_contest_v9 import DTYPE
    report["fields"]=DTYPE.descr
    files["manifest.json"]=dump(report).encode("utf8")
    return files,results


def run():
    p=argparse.ArgumentParser()
    p.add_argument("--export",action="store_true")
    opt=p.parse_args()
    cv2.setNumThreads(1)
    files,results=make()
    preview=files[f"{PREVIEW[0]}_{PREVIEW[1]:03}/station.png"]
    if opt.export:
        check(not PACKAGE.exists() and not SCREEN.exists(),"output exists")
        with PACKAGE.open("xb") as f,zipfile.ZipFile(f,mode="w",compression=zipfile.ZIP_DEFLATED) as zip:
            for name,b in files.items():zip.writestr(name,b)
        with SCREEN.open("xb") as f:f.write(preview)
    with zipfile.ZipFile(PACKAGE) as z:
        check(not z.testzip() and len(z.namelist())==len(files) and
              all(z.read(n)==b for n,b in files.items()) and SCREEN.read_bytes()==preview,"archive mismatch")
    for t in results:print(t["folder"],t["prior_fitted"],t["samples"],t["exported"])
    print("PASS",sha(PACKAGE))


if __name__=="__main__":run()

