"""Build the Markdown evidence report from recorded predictions only. No re-scoring."""
import csv,json,math,datetime,os,re
from collections import Counter
from pathlib import Path
import numpy as np
from freeze import ROOT,OUT,SNAP,SEEDS,sha

METHODS=["joint_H","v7_old","v7_new"]
NAMES=dict(zip(METHODS,["joint_H","原 V7","重构 V7"]))
PREV=ROOT/"board_test_kit/results_v7/blind_20261219_104740_054"
REPORT=ROOT/"docs/V7_EXTERNAL_AND_REAL_BENCHMARK.md"
PREFIX="../board_test_kit/results_v7/external_geo_01/"
def jl(name):
    return [json.loads(x) for x in (OUT/name).read_text(encoding="utf8").splitlines()]

def read_csv(p):
    if not p.exists():return []
    return list(csv.DictReader(p.read_text(encoding="utf-8-sig").splitlines()))

def median(x):
    return float(np.median(x)) if len(x) else np.nan

def fmt(x,n=2):
    return f"{x:.{n}f}" if x is not None and np.isfinite(x) else "—"

def vec(x,n=2):
    return " / ".join(fmt(v,n) for v in x)

def table(lines,cols,data):
    lines.extend(["","|"+"|".join(cols)+"|","|"+"|".join(["---"]*len(cols))+"|"])
    for row in data:
        assert len(row)==len(cols),(row,cols)
        lines.append("|"+"|".join(str(x).replace("|","／").replace("\n"," ") for x in row)+"|")
    lines.append("")

def binomial(plus,minus):
    n=plus+minus
    return min(1.,2*sum(math.comb(n,k) for k in range(min(plus,minus)+1))/2**n)

def check():
    h=json.loads((OUT/"held.ok").read_text())
    for k,name in [("original","held.jsonl"),("continued","held_resume.jsonl"),("resume_manifest","resume_manifest.json")]:
        if h[k]!=sha(OUT/name):raise ValueError("evidence changed: "+name)
    if sha(OUT/"freeze.json")!=(OUT/"freeze.sha256").read_text().strip():raise ValueError("freeze mismatch")
    m=json.loads((OUT/"freeze.json").read_text())
    for key,p in m["sources"].items():
        if sha(SNAP/key)!=p:raise ValueError("snapshot changed: "+key)
    for key,digest in m["inputs"].items():
        if key.endswith((".jsonl",".csv")) and sha(ROOT/key)!=digest:raise ValueError("scoring input changed: "+key)
    held=jl("held.jsonl")+jl("held_resume.jsonl")
    assert len(held)==h["count"]==len(set((r["pool"],r["scene"],r["method"]) for r in held))
    return m,held

def synthetic(lines):
    lines.extend(["## V7 合成配对回归","",
        "沿用历史 V7 的两个种子，每个距离各 100 场，逐一对照旧 CSV 的场景键、光照、姿态、基线偏移和尺寸。两组都已有历史结果，只能用于回归。冻结之后每种子执行一次，使用原 720p D96 Q6 单帧生成器和计分器。",
        "通过要求 L/W/H/V 同时满足原规则，0.5 / 1 / 2 / 3 m 分别为 1 / 1.5 / 2 / 3%。按原始数值评分，拒测计失败。门控确认另列，不可用原始通过数代替可信输出。"])
    cols=["种子","距离 m","进度","旧通过","新通过","新增 / 退化","新拒测","旧 / 新 P90 %¹","配对 p","判定"]
    data=[]
    keys="dist_mm idx seed light yaw_deg dy_true d_cx gt_L gt_W gt_H".split()
    done=good=degrade=0
    status=OUT/"synthetic/status.log"
    for seed in SEEDS:
        stem=f"unseen_frozen_v7_seed{seed}"
        old=read_csv(PREV/(stem+"_scenes.csv"))
        fresh=read_csv(OUT/"synthetic"/(stem+"_scenes.csv"))
        assert len(old)==400
        completed=status.exists() and f"DONE {seed} " in status.read_text(encoding="utf-8-sig")
        for z in (500,1000,2000,3000):
            a=[r for r in old if r["dist_mm"]==str(z)]
            b=[r for r in fresh if r.get("dist_mm")==str(z) and None not in r.values() and r.get("pass") in ("1","0")]
            count=len(b)
            assert len(a)==100 and count<=100 and all(all(x[k]==y[k] for k in keys) for x,y in zip(a,b))
            if count!=100 or not completed:
                data.append([seed,z/1000,f"{count}/100",sum(int(r["pass"]) for r in a),"—","—","—","—","—","待完整批次验签"])
                continue
            done+=1
            before,after=[sum(int(r["pass"]) for r in item) for item in (a,b)]
            def p90(item):
                vals=[float(r["max_abs_pct"]) for r in item if r["reject"]=="0" and np.isfinite(float(r["max_abs_pct"]))]
                return fmt(np.percentile(vals,90)) if vals else "—"
            plus=sum(x["pass"]=="0" and y["pass"]=="1" for x,y in zip(a,b))
            minus=sum(x["pass"]=="1" and y["pass"]=="0" for x,y in zip(a,b))
            verdict="退化" if after<before else "持平" if after==before else "提高"
            good+=after>=95
            degrade+=after<before
            data.append([seed,z/1000,"100/100",before,after,f"{plus} / {minus}",sum(int(y["reject"]) for y in b),
                         f"{p90(a)} / {p90(b)}",fmt(binomial(plus,minus),5),verdict])
    table(lines,cols,data)
    lines+=["¹ P90 只采用有有限误差的数值输出。配对 p 为双侧精确 McNemar 检验，未校正多重比较。单纯持平不代表已证明统计非劣。",""]
    if done==8:
        lines+=[f"8 个距离与种子组合中，{good} 组达到 95/100，{degrade} 组通过数下降。",""]
    else:lines+=[f"已完成并验签 {done}/8 格，不能提前确认无退化。",""]

def main():
    manifest,held=check()
    dev=jl("base.jsonl")+jl("dev4.jsonl")
    sets={"开发":dev,"留出":held}
    def pick(rows,pool,method):
        return [r for r in rows if r["pool"]==pool and r["method"]==method]
    lines=["# OmniStereo PG200 V7 外部几何与实拍评测","",
           "更新于 "+datetime.datetime.now().astimezone().isoformat(timespec="seconds")+"。仅从已落盘预测生成。","",
           "**保留几何候选，暂不作为默认比赛计量版本。** 桌面法向和前景识别有改善。Parcel3D 的尺寸覆盖和高度可靠性不足，160×120 实拍不能验收高分辨率三维测量。",
           "当前默认工作站仍使用 V7.1。离线研究版本通过 `software/host_pc/workstation_v7.py --geometry-v7` 选择，指定与帧绑定的标定和 UDP 来源。该入口接收 UDP V5 已校正图及 Q6，不能直接接收 V8 的 OSV8 原图包。","",
           "## 数据与冻结","",
           f"冻结时间 {manifest['frozen']}。清单 SHA-256 为 `{sha(OUT/'freeze.json')}`。固定了 {len(manifest['sources'])} 个 Python 文件和 {len(manifest['inputs'])} 个输入及基线证据。代码、参数和图像分开归档。详见 [冻结清单]({PREFIX}freeze.json)。",
           "开发只用 mOSD learn0–16 与 Parcel3D train 的 10 组。未用历史 OV5640、外部留出或合成盲测调参数。没有神经网络、真值框或尺寸先验。实拍的视差通过 AD-Census、SGM、ZNCC11 定点参考模型离线重建，未将 CPU 回放计入板端吞吐。",
           f"评测中原 V7 在空点集上取百分位中断。已保存 [原始日志]({PREFIX}held.err)，将中断项计失败，随后只处理此前没有评测的场景与算法组合。重构版同例也抛出异常，同样计失败。共 {len(held)} 条无重复记录，见 [前段]({PREFIX}held.jsonl)、[续段]({PREFIX}held_resume.jsonl) 与 [校验]({PREFIX}held.ok)。",
           "原始数值、拒测与发布门槛分别统计。所有误差采用原标注，L/W 统一为水平长边与短边，H 保持竖向，V=LWH。","",
           "## mOSD 桌面与前景","",
           "用组织化 XYZ 的像素投影拟合相机射线，深度换算为等效浮点视差。支撑桌面真值用 1–9 号点的三维总最小二乘法向，前景用 ≥20 的标签，0 和缺失点不参与。标签只进入评分。将估计平面 ±6 mm 内的点定义为预测桌面，报告宏平均。法向误差单位为度。",
           "单目标召回只统计各自选择的主连通域。原版与 joint_H 只有单目标输出，故其全前景列沿用主连通域。新版在选择主目标前保留多实例前景。"]
    stats=[]; per=[]
    for split,rows in sets.items():
        for m in METHODS:
            q=pick(rows,"mosd",m)
            def avg(k):return np.mean([r[k] for r in q if k in r])
            angles=[r["normal_deg"] for r in q if "normal_deg" in r]
            stats.append([split,NAMES[m],f"{len(angles)}/{len(q)}",fmt(avg("normal_deg"),4),fmt(max(angles),4),
                          *[fmt(100*avg(k)) for k in ("desk_acc","desk_iou","recall","all_recall","precision")]])
            for r in q:
                per.append([r["scene"],NAMES[m],r["instances"],fmt(r.get("normal_deg"),4),
                            *[fmt(100*r[k]) for k in ("desk_iou","recall","all_recall","precision")],
                            fmt(r.get("noise_mm")),r.get("reason","通过")])
    table(lines,["分组","算法","法向有效","平均°","最大°","准确率 %","IoU %","主目标召回 %","全召回 %","精确率 %"],stats)
    a,b=[pick(held,"mosd",m) for m in METHODS[1:]]
    wins=sum(x["normal_deg"]>y["normal_deg"] for x,y in zip(a,b))
    losses=sum(x["normal_deg"]<y["normal_deg"] for x,y in zip(a,b))
    lines+=[f"留出法向逐场对照有 {wins} 组改善、{losses} 组变差，双侧符号检验 p={binomial(wins,losses):.5f}。mOSD 已裁掉部分远景，无法单独证明真实房间墙面问题已解决。",""]
    wall=jl("wall_dev.jsonl")
    for name,version in [("原 V7","old"),("重构 V7","new")]:
        q=[r for r in wall if r["version"]==version]
        lines.append(f"- {name} 在 5 个 learn 场景上方缺失区域注入 3.5 m 远墙后，最大法向漂移 {max(r['drift_deg'] for r in q):.5f}°，最大噪声比例变化 {100*max(abs(r['noise_ratio']-1) for r in q):.2f}%。")
    lines.extend(["","## Parcel3D 受控几何评测","",
        "每个 OBJ 按 rot_mat 和 trans_mat 变换至镜头坐标，转换横纵轴符号。按 K 在左右眼分别光栅化三角面，透视正确插值 1/Z，深度缓冲处理遮挡。虚拟基线 30.4 mm，虚拟桌面与最低点相切，使用合成灰度明暗与 Q6 视差。标注框仅用于检查投影，未输入求解器。缺少真实背景深度及第二眼，未检验实际纹理、照明或匹配噪声。各样本的第二眼均为虚拟视角。",
        "joint_H 使用 V6 的 joint_H 路径和 120–4500 mm 范围。原 V7 深度上限 4500 mm。新版补充表面求解分支允许最高 12000 mm，实际有效范围由视差和支持证据限制。覆盖率提高可能来自范围变化。此处不将该变化归因于轮廓本身。",
        "列内误差均为 |预测/标注−1| 的百分比，仅在有输出时统计。不同输出集合的中位数不可视为同样本改进。"])
    parcel=[]; summaries=[]
    for split,rows in sets.items():
        for m in METHODS:
            q=pick(rows,"parcel",m)
            ok=[r for r in q if "errors" in r]
            err=np.abs([r["errors"] for r in ok])
            released=[r for r in ok if r.get("publishable")]
            summaries.append([split,NAMES[m],f"{len(ok)}/{len(q)}",
                              len(released) if m=="v7_new" else "—",vec(np.median(err,axis=0)),
                              vec(np.percentile(err,90,axis=0)),fmt(median([r["normal_deg"] for r in ok]),4)])
            for r in q:
                parcel.append([split,r["scene"][:8],NAMES[m],r.get("category","—"),
                              fmt(r.get("aspect")),fmt(r.get("yaw"),1),fmt(r.get("distance"),0),
                              fmt(r.get("normal_deg"),4),vec(r["errors"]) if "errors" in r else "—",
                              r.get("reason",r.get("warning",r.get("route","—"))),
                              {True:"是",False:"否"}.get(r.get("publishable"),"—")])
    table(lines,["分组","算法","输出","可发布","L/W/H/V P50 %","L/W/H/V P90 %","法向中位数°"],summaries)
    lines.append("三种算法同时有数值输出的留出场景如下。该子集偏向易例，未输出的场景仍留在上表分母。")
    group=[{r["scene"]:r for r in pick(held,"parcel",m) if "errors" in r} for m in METHODS]
    both=sorted(set.intersection(*(set(d) for d in group)))
    table(lines,["算法","共同场景数","L/W/H/V 绝对误差中位数 %"],[
        [NAMES[m],len(both),vec(np.median(np.abs([d[s]["errors"] for s in both]),axis=0)) if both else "—"]
        for m,d in zip(METHODS,group)])
    mesh=read_csv(OUT/"mesh_extent_audit.csv")
    lines+=["几何上存在两种不同的高度定义。模型的表面极值跨度与标签立方体的高并不相同。以下为模型局部 Y 跨度相对标注高度的偏差。它解释了误差中的一部分，不能用来替换标注或事后扣分。",""]
    table(lines,["分组","category_id","场景数","高度跨度偏差中位数 %","最大 %"],[
        [s,k,len(e),fmt(median(e)),fmt(max(e))] for s in ("train","validation") for k in ("0","1")
        for e in [[float(x["signed_extent_gap_pct"]) for x in mesh if x["split"]==s and x["category"]==k]]])
    lines+=["[逐模型审计]("+PREFIX+"mesh_extent_audit.csv) 另列关键点高度与模型跨度。求解器未使用这些字段。即使双眼支持外轮廓，也不能保证形变前的名义高度可辨识。",""]
    for m in METHODS:
        fail=Counter(r.get("reason") for r in pick(held,"parcel",m) if "reason" in r)
        lines.append("- "+NAMES[m]+" 留出失败项包括 "+"、".join(f"{k} × {v}" for k,v in fail.items())+"。")
    lines+=["","## OV5640 实拍","",
            "历史标定为原生 160×120、18 mm 方格、15 对、B=30.397 mm、RMS=0.0866 px。每眼 8 帧平均后原分辨率校正，D32 Q6 严格掩码并打开 ZNCC11。由于标定、视差和掩码流程不同，结果不能与先前桌面手选区域高度直接互换。","",
            "未使用 234151。233701 为裁剪反例，不计入四组。历史记录未给出独立实测 dist_true_mm，不将目录名中的 z500 当成实测距离。历史双目偏移中位数 7.3 ms，234313 的 ae_locked_all 为 false。新版低于 VGA 只作诊断，不能以一律拒测证明裁剪识别有效。"]
    real=[]
    for r in held:
        if r["pool"] not in ("history","crop"):continue
        real.append([r["scene"][-6:],NAMES[r["method"]],vec(r["gt"],0) if "gt" in r else "裁剪",
                     vec(r["pred"][:3],1) if "pred" in r else "—",vec(r["errors"]) if "errors" in r else "—",
                     r.get("reason","数值输出"),r.get("diagnostic_failure","—")])
    table(lines,["时间","算法","真值 mm","预测 mm","有符号 L/W/H/V %","结果","内部诊断"],real)
    lines+=["冻结时 verification/teammate_field_kit/captures 为空，[采集验收记录](../verification/teammate_field_kit/CAPTURE_AUDIT_REPORT.md) 未给出通过的实拍标定包。四个距离档的空桌、开发与盲测均缺测，没有替换成合成数据。未观察到高分辨率真机电线干扰证据，因此未启用框选。",""]
    table(lines,["实测距离","empty_ref","dev_tune","blind_eval"],[[d,"无","0 组","0 组"] for d in ("0.35–0.5 m","1 m","2 m","3 m")])
    synthetic(lines)
    lines+=["## 复现与逐场明细","",
           "工作路径 D:\\FPGA。解释器使用 python -s -B -X utf8。冻结模型位于 [独立目录]("+PREFIX+"frozen/software/host_pc/)，原版保存在 [初始快照]("+PREFIX+"original/metrology_initial.py)。[开发基线]("+PREFIX+"base.jsonl)、[开发新版]("+PREFIX+"dev4.jsonl)、[远墙扰动]("+PREFIX+"wall_dev.jsonl) 与 [合成回归]("+PREFIX+"synthetic/) 保留完整字段。","",
           "以下两条命令只读核验与刷新报告，不重新推理。","","~~~powershell",
           "python -s -B -X utf8 verification/v7_verify/geometry/freeze.py verify",
           "python -s -B -X utf8 verification/v7_verify/geometry/report.py","~~~","","### mOSD 全场明细"]
    table(lines,["场景","算法","实例","法向°","桌面 IoU %","主召回 %","全召回 %","精确率 %","噪声 mm","状态"],per)
    lines+=["### Parcel3D 全场明细","",
            "场景使用 UUID 前八位，图像深度为可见网格 Z 中位数，yaw 为模型 X 轴投影方位。单场误差保留正负号。未输出时原因写入状态列。"]
    table(lines,["分组","ID","算法","类","长宽比","yaw°","Z mm","法向°","有符号 L/W/H/V %","状态","发布"],parcel)
    tmp=REPORT.with_suffix(f".{os.getpid()}.tmp")
    # The V7 capture audit and experiment files are local-only.
    def evidence(m):
        return f"{m[1]}（本机 `{m[2]}`）"
    text=re.sub(r"\[([^\]\n]+)\]\(\.\./((?:board_test_kit/results_v7/|verification/teammate_field_kit/)[^)\n]*)\)", evidence, "\n".join(lines))
    tmp.write_text(text+"\n",encoding="utf8")
    tmp.replace(REPORT)
    print("Report refreshed",REPORT)


if __name__=="__main__":main()

