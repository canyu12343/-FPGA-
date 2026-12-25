"""Read-only mOSD learn evidence review. Do not load held-out samples."""
import argparse,hashlib,json,csv,io,os
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/"verification/board_test_kit/results_v9"
BASE=OUT/"mosd_learn02"
REF=OUT/"mosd_learn01"
DOC=ROOT/"docs/V9_SUPPORT_TRANSFER.md"
KIND={"native":"原始 Kinect 深度","q6":"同图 Q6","shallow":"转浅＋Q6","gap":"转浅＋远墙＋缺口"}
METHOD={"joint_H":"joint_H","v7":"V7","v9":"V9 降采样","finite":"V9 可见范围"}
def need(x,text):
    if not x:raise ValueError(text)
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def read(f):return json.loads(f.read_text(encoding="utf8"))
def link(f):return os.path.relpath(f,DOC.parent).replace(chr(92),"/")

def review(folder):
    gate=read(folder/"complete.json")
    src=read(folder/"sources.json")
    need(sha(folder/"scenes.jsonl")==gate["records"] and sha(folder/"sources.json")==gate["sources"],"evidence hash")
    allowed={f"datasets_external/mOSD/learn/learn{i}.pcd" for i in range(25)}
    need({k for k in src if k.endswith(".pcd")}==allowed,"not a train packet")
    for k,v in src.items():
        f=ROOT/k if k in allowed else folder/Path(k).name
        need(sha(f)==v,"snapshot changed "+k)
    rows=list(map(json.loads,(folder/"scenes.jsonl").read_text().splitlines()))
    keys=[(x["scene"],x["kind"],x["method"]) for x in rows]
    expected={(f"learn{i}",k,m) for i in range(25) for k in KIND for m in METHOD if m!="finite" or folder==BASE}
    need(set(keys)==expected and len(keys)==len(expected)==gate["n"],"overlap or gap")
    for row in rows:
        need(all(0<=row[k]<=1 for k in ("desk_acc","desk_iou","all_recall","main_recall","precision")),"bad ratio")
        need(row["wall_fg"]+row["wall_desk"]<=row["wall_px"] or row["method"]=="joint_H","wall count")
    return {k:v for k,v in zip(keys,rows)}


def summarize(rows):
    def mean(k):return np.mean([r[k] for r in rows])
    valid=[r for r in rows if "angle" in r]
    angles=[r["angle"] for r in valid]
    noise=[r["noise"] for r in valid]
    return (f"{len(valid)}/{len(rows)}|{np.mean(angles):.4f}|{max(angles):.4f}|{np.median(noise):.2f}|"
            +"|".join(f"{100*mean(k):.2f}" for k in ("desk_acc","desk_iou","all_recall","precision"))+
            f"|{sum(r['wall_fg'] for r in rows)}|{sum(r['wall_desk'] for r in rows)}")


def run(check):
    new=review(BASE)
    ref=review(REF)
    def stable(x):return {k:v for k,v in x.items() if k!="ms"}
    for k,v in ref.items():need(stable(v)==stable(new[k]),"changed baseline "+str(k))
    rows=list(new.values())
    def wall(method):return [r for r in rows if r["method"]==method and r["kind"]=="gap"]
    wall_n=sum(r["wall_px"] for r in wall("finite"))
    prior=sum(r["wall_fg"] for r in wall("v9"))
    after=sum(r["wall_fg"] for r in wall("finite"))
    a=[r["tilt_deg"] for r in wall("finite")]
    s=["# V9 桌面可见范围与远墙干扰","",
       f"25 组 mOSD 训练点云，四种输入，四套方法。可见范围筛选使人工加入的 {wall_n:,} 个远墙像素中被选为前景的数量由 {prior:,} 降至 {after:,}。这里测试的是支撑面和分割。没有运行任何尺寸回归、实拍或盲测。","",
       "## 样本与限制","",
       "- 仅使用 learn0–16 单箱和 learn17–24 堆叠箱。原始 Kinect 点云以有效 XYZ 拟合针孔内参，换算成 30.4 mm 等价浮点视差。原始深度没有经过 OV5640 或 SGM。Q6 组只加 1/64 像素量化和 D96 有效范围。",
       f"- 转浅组把可见点云绕可见点中位位置的相机 X 轴旋转 −17°，按最近可见点重投影，保留遮挡产生的缺口。压力组再将左侧部分改为 5.4 m 远墙，右侧另挖去一条深度带。按重投影后桌面标签估计的俯角为 {min(a):.2f}° 到 {max(a):.2f}°。这些是同一批样本的派生场景，不能当作新拍的照片或独立样本。",
       "- 标号 1–9 的桌面点做正交平面拟合，只用于评分。前景按 ≥20 的可见物体点定义。算法只接收灰度、视差、有效位、射线和相机参数。插入远墙和缺口的位置不读取标签。桌面判定带为 ±6 mm，统计范围包括有效桌面、物体和新增远墙。",
       "- V9 降采样只降低平面候选拟合的采样密度，保留真实内参。实验版从本帧可见支撑面估计远端边界，只允许实测桌面附近和更近的点参与前景判断。缺少足够支撑区域时不缩小合法范围。当前结果尚不能证明窄桌、玻璃桌和不连续高台不会被错删。","",
       "## 分组结果","",
       "角度列为法向误差，单位度。噪声列为各方法估计桌面噪声的中位数，单位 mm。其余百分比为逐场景等权平均。joint_H 只有主连通域，其他方法保留所有前景，因此不能把主目标召回与多物体召回直接等同。",""]
    for g,name in [("boxes","单箱 17 组"),("stacked","堆叠 8 组")]:
        s+=["### "+name,"","|输入|方法|法向有效|角度平均|最大|噪声|准确率 %|桌面 IoU %|前景召回 %|精确率 %|墙作前景 px|墙作桌面 px|",
              "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
        for k,kind in KIND.items():
            for m,label in METHOD.items():
                sub=[x for x in rows if (x["group"],x["kind"],x["method"])==(g,k,m)]
                s.append(f"|{kind}|{label}|{summarize(sub)}|")
        s.append("")
    s+=["## 工程结论","",
        "保留可见范围作为独立候选。新增远墙干扰时，前景精确率改善，法向角度平均值略有退化，因此不能把它描述为平面精度提升。真实室内还需要用同机位空桌检查前后漂移，用开发包核对最远处的箱体是否被误删。",
        "",f"已逐项核对[第一轮 300 条记录]({link(REF/'scenes.jsonl')})与[加入可见范围后的 400 条]({link(BASE/'scenes.jsonl')})，三套共同方法除耗时外数值一致。保留[源码及输入指纹]({link(BASE/'sources.json')})。", "",
        "使用以下命令只核查原始证据和本报告，不运行新评测。","","~~~powershell","python -B -s -X utf8 verification/v9_verify/report_support.py --check","~~~",""]
    body="\n".join(s)
    if check:need(DOC.read_text(encoding="utf8")==body,"stale report")
    else:DOC.write_text(body,encoding="utf8")
    print("PASS",len(rows),"rows,",len(ref),"baseline agreements, false wall foreground",prior,after)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--check",action="store_true")
    run(p.parse_args().check)
