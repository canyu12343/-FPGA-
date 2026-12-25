"""Draw from the recorded TRAIN-only decisions. No image enters the workstation."""
import json
from compare_surface import manifests,inputs,far_data,far_inputs,sha,ROOT
from contest_view_v9 import np,cv2,txt,aim,line,FG,BG,CARD,GREEN,BLUE,YELLOW,RED,SUB
DOC=ROOT/"verification/board_test_kit/results_v9/surface_train_20261220_173054_892969.json"


def main():
    if sha(DOC)!="d6994caa107c2ce2a77915288bb81c9bc7a01cc8e0b8f97382f86186488c0562":
        raise ValueError("evidence mismatch")
    result=json.loads(DOC.read_bytes())
    examples={(r["group"],r["index"]):r for r in result["cases"]}
    cases=manifests()
    far=far_data()
    canvas=np.full((950,1640,3),BG,"u1")
    txt(canvas,34,32,"双目定位    /    如何区分薄盒、平面印刷和桌面纹理",32,FG,True)
    txt(canvas,1605,38,"开发数据     ·     3 m     ·     合成双目",20,YELLOW,True,right=True)
    txt(canvas,35,93,"橙色框为原定位器，青色框为双目复核结果。图中显示左眼原始像素，位置误差按可见面质心计算。",18,SUB)
    def fetch(group,i):
        item=far[i] if group=="far_vga" else cases[group][1][i]
        row=examples[group,i]
        if item["sha256"]!=row["sha256"]:raise ValueError("input")
        left=(far_inputs(i,item) if group=="far_vga" else inputs(group,i,item))[0]
        return row,cv2.cvtColor(left,cv2.COLOR_GRAY2BGR)
    def mark(rgb,row,mode,s=1.,offset=(0,0)):
        det=row[mode]["result"]
        if not det["found"]:return
        color=GREEN if mode=="checked" else YELLOW
        tl,br=np.array(det["box"]).reshape(2,2)
        xy=lambda point:tuple(np.rint((np.array(point)-offset)*s).astype(int))
        cv2.rectangle(rgb,xy(tl),xy(br+1),color,3)
        if s>=1:aim(rgb,*xy((det["u"],det["v"])),color)
    row,rgb=fetch("texture",13)
    w=cv2.resize(rgb,(720,405),interpolation=cv2.INTER_AREA)
    for mode in ("depth","checked"):mark(w,row,mode,720/1280)
    canvas[149:554,34:754]=w
    enlarged=cv2.resize(rgb[288:432,496:784],(540,270),interpolation=cv2.INTER_LINEAR)
    mark(enlarged,row,"checked",540/288,(496,288))
    canvas[149:419,775:1315]=enlarged
    txt(canvas,775,449,"重复纹理    /    720p",19,FG,True)
    txt(canvas,775,485,"原定位器选中了远处的横条纹。双目复核把定位框移回薄盒。",17,SUB)
    txt(canvas,775,521,"右上为左图中心区域的放大图。",17,SUB)
    for y,mode,label,col in [(161,"depth","原定位误差",YELLOW),(295,"checked","复核后误差",GREEN)]:
        txt(canvas,1348,y,label,18,SUB)
        txt(canvas,1348,y+41,f'{row[mode]["score"]["surface_3d_error_mm"]:.1f} mm',33,col,True)
    txt(canvas,1348,459,"框交并比",18,SUB)
    txt(canvas,1348,497,"0.00   →   0.78",26,FG,True)
    line(canvas,34,579,1606,579)
    for x,i,title,note,col in [(34,2,"立体盒","复核后检出，框交并比 0.88。",GREEN),
                               (569,3,"同轮廓平面印刷","原定位误报，复核后未报物体。",GREEN),
                               (1104,14,"漏检示例","立体目标证据不足，仍未检出。",RED)]:
        row,rgb=fetch("far_vga",i)
        panel=cv2.resize(rgb[110:358,112:528],(348,208),interpolation=cv2.INTER_AREA)
        for mode in ("depth","checked"):mark(panel,row,mode,348/416,(112,110))
        canvas[609:817,x:x+348]=panel
        txt(canvas,x+369,620,"VGA",16,BLUE,True)
        txt(canvas,x+369,657,title,17,FG,True)
        txt(canvas,x+369,700,"编号 %03d"%i,15,SUB)
        txt(canvas,x,839,note,18,col,True)
    txt(canvas,34,904,"仅使用 Parcel3D 训练形状的合成投影。新增 VGA 远距开发组中，2 m 定位 20/20，3 m 定位 13/20，平面误报 0/40。",17,SUB)
    file=DOC.parent/"surface_examples.png"
    ok,raw=cv2.imencode(".png",canvas)
    if not ok:raise ValueError("png")
    if file.exists() and file.read_bytes()!=raw.tobytes():raise ValueError("existing image differs")
    if not file.exists():file.write_bytes(raw.tobytes())
    print("PASS",file,sha(file))


if __name__=="__main__":main()
