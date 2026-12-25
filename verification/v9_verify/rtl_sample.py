"""An explicitly synthetic, independently replayable training example from a Verilated wire burst."""
from object_transfer import (Path,OUT,SIM,ROOT,sha,check,inputs,record,decode,frame_hash,verify,
                             json,np,cv2,at_pixel,protocol,hashes,predict)
from contest_mesh_v9 import visible,_select_samples,_encode,solid
from contest_inspect_v9 import render
from contest_record_v9 import dump
from test_contest_mesh import verify as mesh_verify,check_solid
import zipfile,hashlib,argparse
TRANSFER=OUT/"object_transfer_20261220_190811_995137.json"
WIRE=OUT/"objects_20261220_190040_397456.json"
NAME="OSC9_RTL_TRAIN_011"
PAGE=OUT/(NAME+".html")
BUNDLE=OUT/(NAME+".zip")


def content():
    bank=json.loads(TRANSFER.read_bytes())
    root=SIM/bank["wire"]
    check(root.name==WIRE.stem and bank["receipt"]==sha(WIRE) and bank["sources"]==hashes(),"training receipt")
    check(record(root)==json.loads(WIRE.read_bytes()),"wire changed")
    g,i="near_vga",11
    roster=inputs()
    f=decode(root/g,roster,g)[2]
    item=roster[g,i]
    row=next(t for t in bank["rows"] if (t["group"],t["index"])==(g,i))
    check(not f["calib_id"] and f["frame_id"]==3 and row["source"]==item["sha256"] and
          frame_hash(f)==row["rtl"] and f["crc32"]==row["wire_crc32"],"wrong frame")
    raw=(root/g/"core_3.raw").read_bytes()
    fields=np.frombuffer(raw,dtype=protocol.DTYPE).reshape(480,640)
    check(all(np.array_equal(fields[key],f[key]) for key in fields.dtype.names),"bad source raster")
    readout=at_pixel(f,row["live_readout"]["u"],row["live_readout"]["v"],None)
    check(readout==row["live_readout"] and readout["reason"]=="uncalibrated" and "z_mm" not in readout,"live gate")
    cam=dict(item["cam"])
    fit=row["wire"]["prediction"]["fit"]
    replay=predict(f["left"],f["right"],f["disp_q"],f["conf"],cam)["fit"]
    check(replay==fit,"different offline measurement")
    verify(fit["quality"],fit["dimensions_mm"],cam)
    model=dict(fit,last=f["frame_id"],calib_id=0,n=1,source="simulation")
    try:visible(f,model,cam)
    except ValueError as e:check(str(e)=="mesh_source","unknown guard")
    else:raise AssertionError("identity frame entered live model")
    v,ids,stats=_select_samples(fields["disp_q"],fields["conf"],fields["left"],model,cam)
    mesh_verify(f,cam,v,ids)
    check(stats["vertices"]>100 and stats["triangles"]>100,"no surface")
    ply,stats=_encode(v,ids,stats)
    obj=solid(model)
    check_solid(obj,model)
    page=render(model,ply,stats,"train")
    check(b'"simulation":true' in page,"missing simulation tag")
    files={"surface.ply":ply,"inferred.obj":obj,"view.html":page,"core_3.raw":raw}
    readme="""# PG200 双目三维样例

在浏览器打开 view.html，可旋转和缩放。数据来自按 Parcel3D 训练箱体比例生成的双目图像，经过 RGB565、双目采集、校正、D96、Q6、置信筛选与以太网的 RTL 仿真。该样例由开发集中通过尺寸筛选的一例生成，不能代表全体精度。

- core_3.raw 与本次仿真以太网解码的第 3 帧逐字节相同。图像 640×480，逐行逐像素。每点依次是原始左灰度、原始右灰度、校正左灰度、校正右灰度、16 位小端 Q6 和置信字节，共 7 字节。
- surface.ply 仅含通过几何筛选的原始 Q6 采样点。坐标为左相机毫米，X 向右、Y 向下、Z 向前。每点可按像素坐标核对 Q6 和置信字节。三角形只连接相邻像素。
- inferred.obj 含拟合的六个面，遮挡面属于几何推断。训练相机采用名义内参和基线，仅在离线计算中使用。
- 原始校正标识保持为零。现场读数与现场建模入口均拒绝该帧。未采集实物，未上板实测。
"""
    files["README.md"]=readme.encode("utf8")
    meta=dict(simulation=True,physical=False,calib_id=0,live_readout=readout,live_mesh_rejected=True,
              nominal_camera=cam,offline_geometry=model,statistics=stats,source=bank["wire"],
              frame_sha256=row["rtl"],wire_crc32=f["crc32"],train_index=i,group=g,
              sources={x.name:sha(x) for x in (TRANSFER,WIRE,Path(__file__),ROOT/"software/host_pc/contest_mesh_v9.py",
                       ROOT/"software/host_pc/contest_inspect_v9.py",ROOT/"software/host_pc/contest_inspect_v9.html")},
              sha256={k:hashlib.sha256(v).hexdigest() for k,v in files.items()})
    files["manifest.json"]=dump(meta).encode("utf8")
    return files,stats


def check_package(export):
    files,stats=content()
    if export:
        if PAGE.exists() or BUNDLE.exists():raise ValueError("fixture exists; run without --export")
        with BUNDLE.open("xb") as fh,zipfile.ZipFile(fh,"w",compression=zipfile.ZIP_DEFLATED) as z:
            for name,b in files.items():z.writestr(name,b)
        with PAGE.open("xb") as fh:fh.write(files["view.html"])
    check(PAGE.read_bytes()==files["view.html"],"page differs")
    with zipfile.ZipFile(BUNDLE) as f:
        check(f.testzip() is None and len(f.namelist())==len(files) and
              {k:f.read(k) for k in f.namelist()}==files,"package mismatch")
    print("PASS offline RTL only",stats,sha(BUNDLE))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--export",action="store_true")
    cv2.setNumThreads(1)
    check_package(cli.parse_args().export)
