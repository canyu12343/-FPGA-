"""Numerical development view. Never loaded by the station. Only Parcel3D train synthetic data."""
from compare_runtime_fit import manifests,inputs,ROOT,sha,measure_box_v9,measurement_gate,box_pose
from contest_view_v9 import np,cv2,txt,line,aim,Dashboard,PointView,FG,BG,SUB,YELLOW,BLUE,GREEN
from contest_locator_v9 import locate
from contest_record_v9 import sample_id
from pathlib import Path
import hashlib,zlib,json


def main():
    index=11
    group="near_vga"
    _,items=manifests()[group]
    item=items[index]
    left,right,q,c=inputs(group,index,item)
    cam=item["cam"]
    detector=locate(q,c,cam,(left,right))
    box=measure_box_v9(left,right,q,**cam,conf_u8=c,numeric="cached")
    if not (detector["found"] and box.get("publishable") and measurement_gate(box,q.shape).get("valid")):
        raise ValueError("demo case no longer solves")
    pose=box_pose(box,cam)
    dims=[float(box[k]) for k in ("L_mm","W_mm","H_mm")]
    # Private plot key, labelled offline throughout. No hardware certificate or transmitted frame.
    sample=dict(frame_id=index,left=left,right=right,conf=c,disp_q=q,width=640,height=480,
                generation=0,calib_id=int(item["sha256"][:8],16),cfg_epoch=0,certificate={"tick":0},
                crc32=zlib.crc32(q.tobytes()))
    model=dict(source="development",last=index,tick=0,calib_id=sample["calib_id"],frame_keys=[sample_id(sample)],
               n=1,dimensions_mm=dims,**pose)
    dash=Dashboard(cam)
    view=PointView()
    view.focus(model,cam)
    view.turn(.85,.02)
    screen=view.draw(sample,dash,step=1,simulation=True,model=model)
    canvas=np.full((900,1640,3),BG,"u1")
    canvas[30:66,32:39]=GREEN
    txt(canvas,56,31,"OmniStereo",34,FG,True)
    txt(canvas,292,36,"定位与三维拟合",26,FG,True)
    txt(canvas,1608,38,"Parcel3D 训练形状   /   合成双目   /   非实拍",21,YELLOW,True,right=True)
    line(canvas,32,97,1608,97)
    txt(canvas,32,122,"左目图像与可见面中心",21,FG,True)
    txt(canvas,548,126,"640 × 480",17,SUB,right=True)
    txt(canvas,592,122,"三维点云与箱体拟合",21,FG,True)
    txt(canvas,1608,125,"Q6 黄金模型     /     相机坐标系     /     mm",17,SUB,right=True)
    a=cv2.cvtColor(left,cv2.COLOR_GRAY2BGR)
    x,y,r,b=detector["box"]
    cv2.rectangle(a,(x,y),(r,b),GREEN,2,cv2.LINE_AA)
    aim(a,round(detector["u"]),round(detector["v"]),GREEN)
    canvas[165:552,32:548]=cv2.resize(a,(516,387),interpolation=cv2.INTER_AREA)
    canvas[165:692,592:1608]=cv2.resize(screen[77:715,24:1256],(1016,527),interpolation=cv2.INTER_AREA)
    txt(canvas,32,582,"可见面中心",17,GREEN,True)
    txt(canvas,32,621,f"图像坐标     ({detector['u']:.1f}, {detector['v']:.1f})  px",19)
    txt(canvas,32,661,"相机 XYZ     "+"    ".join(f"{v:.1f}" for v in detector["xyz_mm"])+"  mm",19)
    line(canvas,32,725,1608,725)
    txt(canvas,32,753,"拟合长 × 宽 × 高",18,SUB)
    txt(canvas,32,793," × ".join(f"{v:.1f}" for v in dims)+"  mm",27,FG,True)
    txt(canvas,592,753,"几何中心 XYZ",18,SUB)
    txt(canvas,592,793,"    ".join(f"{v:.1f}" for v in pose["xyz_mm"])+"  mm",27,FG,True)
    txt(canvas,1192,753,"长方体体积",18,SUB)
    txt(canvas,1192,793,f"{np.prod(dims)/1000:.1f}  cm³",27,FG,True)
    txt(canvas,32,857,"开发样本 011    /    绿色标记来自可见表面，白黄线框来自独立的双目几何拟合。仅展示工作流程，不能用于实物精度验收。",16,SUB)
    out=ROOT/"verification/board_test_kit/results_v9"
    path=out/"fit_train_011.png"
    ok,raw=cv2.imencode(".png",canvas)
    assert ok
    if path.exists() and path.read_bytes()!=raw.tobytes():path=out/("fit_train_011_"+hashlib.sha256(raw).hexdigest()[:10]+".png")
    if not path.exists():path.write_bytes(raw.tobytes())
    print(path,sha(path))
    print("PASS training-only illustration, visible target and independent cuboid fit")


if __name__=="__main__":main()
