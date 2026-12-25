"""Rebuild the geometry development report from observations and scored predictions only.

No solver import, no new train run, no validation/heldout/camera inputs. All paths
are allowlisted. A manifest proves which revisions and inputs were compared.
"""
import argparse, csv, hashlib, io, json, math
from pathlib import Path
from collections import Counter
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/"verification/board_test_kit/results_v9"
CACHE=ROOT/".sim_out/v9"
FAMILY={"texture":"周期纹理 720p","photo":"非周期纸面 720p","near_vga":"周期纹理 VGA","exact":"理想视差 720p","mesh":"原姿态 OBJ"}
BASIC=("matched_joint","base","lsingle")
CAMERA=("texture","photo","near_vga")
STAGES=("h2","j","k","l")
TEMP=("lpre_single","lpost_single","lpre","lpost")
TITLE={"matched_joint":"joint_H","base":"V7 几何","lsingle":"V9 单帧","h2":"H2 梯度","j":"J 光度积分",
       "k":"K 加空桌","l":"V9 加空桌与光学卷积","lpre_single":"8 帧匹配前","lpost_single":"8 帧匹配后",
       "lpre":"空桌 + 8 帧匹配前","lpost":"空桌 + 8 帧匹配后"}
LIMITS={500:1.,1000:1.5,2000:2.,3000:3.}
SOLVER=("observed_cuboid_v9.py","plane_alignment_v9.py","contour_likelihood_v9.py","desk_contrast_v9.py","contour_psf_v9.py")
def need(ok,msg):
    if not ok:raise ValueError(msg)

def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as fp:
        for block in iter(lambda:fp.read(1024*1024),b''):h.update(block)
    return h.hexdigest()

def read(p):
    return json.loads(p.read_text(encoding="utf8"))

def load(temporal=True):
    files={}
    data={}
    def pin(p):
        key=p.relative_to(ROOT).as_posix()
        value=sha(p)
        need(value==files.setdefault(key,value),key+" changed")
        return value
    pin(Path(__file__).resolve())
    engine={}
    for g in FAMILY:
        base=CACHE/"optical_train"/g
        cf=base/"cases.json"
        ids=read(cf)
        parent=pin(cf)
        rows=ids["rows"]
        N={"mesh":10,"exact":80}.get(g,40)
        need(len(rows)==N and ids["group"]==g and len({r['info']['scene'] for r in rows})==10,"training sample counts")
        for ix,item in enumerate(rows):
            path=base/f"view_{ix:03d}.npz"
            need(item["file"]==path.name and sha(path)==item["sha256"],"broken observation "+str(path))
        if g in CAMERA:
            ref=CACHE/"empty_train"/g
            rh=pin(ref/"manifest.json")
            ri=read(ref/"manifest.json")
            need(ri["origin"]==parent and len(ri["hashes"])==N,"reference origin")
            for ix in range(N):
                f=ref/f"empty_{ix:03d}.npy"
                need(sha(f)==ri["hashes"][f.name],"reference hash")
        if g=="photo" and temporal:
            seq=CACHE/"bursts_train/batch01"
            burst=read(seq/"manifest.json")
            bh=pin(seq/"manifest.json")
            need(burst["parent"]==parent and burst["start"]==pin(seq/"start.json") and len(burst["rows"])==N,"incomplete burst")
            for ix,b in enumerate(burst["rows"]):
                need(b["index"]==ix and b["sha256"]==sha(seq/f"burst_{ix:03d}.npz"),"bad burst")
        for version in BASIC+(STAGES if g in CAMERA else ())+ (TEMP if g=="photo" and temporal else ()):
            loc=OUT/f"fit_{version}_{g}"
            for name in ("manifest.json","scenes.jsonl","summary.json"):pin(loc/name)
            m=read(loc/"manifest.json")
            need(m["group"]==g and m["stimuli"]==parent, "stimuli mismatch")
            need(m["method"]=={"base":"v7","matched_joint":"joint_H"}.get(version,"v9"),"solver mismatch")
            need(m.get("empty_reference")== (rh if version in ("k","l","lpre","lpost") else None),"reference mismatch")
            for file in loc.glob("*.py"):
                need(pin(file)==m["sources"].get(file.name),f"missing source {file}")
            if version in ("l","lsingle",*TEMP):
                for key in SOLVER:
                    sig=m["sources"][key]
                    need(engine.setdefault(key,sig)==sig and (loc/key).exists(),"candidate mismatch")
            if version in TEMP:
                route="pre" if "pre" in version else "post"
                need(m["burst"]==route and m["burst_id"]=="batch01" and m["batch"]==bh,"burst mismatch")
            else:need(m.get("burst") is None,"unexpected fusion")
            raw=[json.loads(s) for s in (loc/"scenes.jsonl").read_text(encoding='utf8').splitlines()]
            need(len(raw)==N,"truncated predictions")
            for i,(r,obs) in enumerate(zip(raw,rows)):
                info=obs["info"]
                need(r["index"]==i and all(r[k]==info[k] for k in ("scene","truth","pitch","yaw","z")),"metadata mismatch")
                need(not r["release"] or r["valid"],"cannot release rejected frame")
                ok=False
                if r["valid"]:
                    ratios=np.array(r["pred"])/info["truth"]
                    err=np.r_[ratios,ratios.prod()]*100-100
                    need(np.all(ratios>0) and np.allclose(err,r['err'],rtol=0,atol=1e-8),"bad signed error")
                    ok=g!="mesh" and bool(np.max(np.abs(err))<LIMITS[r["z"]])
                need(bool(r["passed"])==ok,"acceptance mismatch")
                if version in TEMP:need("mae" not in r and "fraction" not in r,"copied single-frame score")
            summary=read(loc/"summary.json")
            for k,ss in summary.items():
                part=[r for r in raw if k=="mesh" or f"{r['pitch']}/{r['z']}"==k]
                need(ss["n"]==len(part) and ss["valid"]==sum(r["valid"] for r in part),"valid disagreement")
                if g!="mesh":need(ss["passed"]==sum(bool(r["passed"]) for r in part),"score disagreement")
            need(sum(s["n"] for s in summary.values())==N,"subset")
            data[version,g]=raw
    nd=OUT/"nominal_a01"
    done=read(nd/"done.json")
    pin(nd/"done.json")
    need(pin(nd/"train_nominal.py")==read(nd/"sources.json")["verification/v9_verify/train_nominal.py"],"nominal code")
    need(pin(nd/"cases.jsonl")==done["records"] and pin(nd/"sources.json")==done["source"],"nominal run")
    nominal=[json.loads(row) for row in (nd/"cases.jsonl").read_text(encoding='utf8').splitlines()]
    need(len(nominal)==10,"nominal count")
    for i,item in enumerate(nominal):
        need(i==item["index"] and item["projection_px"]<.2 and item["dimension_residual_mm"]<.25,"3D frame mismatch")
        for v in BASIC:
            r=data[v,"mesh"][i]
            y=item["methods"][v]
            need(item["scene"]==r["scene"] and item["truth"]==r["truth"],"matched native scene")
            if y["valid"]:
                rel=np.array(y["pred"])/r["truth"]
                need(np.allclose(100*(np.r_[rel,rel.prod()]-1),y["err"],atol=1e-8,rtol=0),"nominal err")
    return data,dict(files=files,solver=engine,temporal=temporal)

def stats(rows):
    passed=sum(bool(r["passed"]) for r in rows)
    rel=[r for r in rows if r["release"]]
    good=sum(bool(r["passed"]) for r in rel)
    valid=[r for r in rows if r["valid"]]
    det=np.array([r["err"] for r in valid])
    p=np.percentile(np.abs(det),[50,90],axis=0) if valid else None
    signed=np.median(det,axis=0) if valid else None
    return dict(n=len(rows),ok=passed,valid=len(valid),sent=len(rel),good=good,bad=len(rel)-good,
                missed=passed-good,p=p,signed=signed,ms=np.median([r["ms"] for r in rows]))

def fmt(a):
    return " / ".join(f"{v:.2f}" for v in a) if a is not None else "—"

def tabulate(rows):
    return "\n".join(["|"+"|".join(str(v) for v in row)+"|" for row in [rows[0],["---"]*len(rows[0]),*rows[1:]]])

def by(rows,v,point):
    q=stats(rows)
    return [point,TITLE[v],len(rows),q["valid"],q["ok"],*([q[k] for k in ("sent","good","bad","missed")] if v!="matched_joint" else ["—"]*4),
            round(q["ms"])]

def pairing(one,two):
    need(len(one)==len(two) and all(a['index']==b['index'] for a,b in zip(one,two)),"unpaired")
    gain=sum(bool(b["passed"]) and not a["passed"] for a,b in zip(one,two))
    lost=sum(bool(a["passed"]) and not b["passed"] for a,b in zip(one,two))
    return f"+{gain} / −{lost}"

def save_if_same(f,body):
    # Every named export is immutable once produced. Editing prose is safe,
    # but revisions of raw predictions or scoring require a new snapshot.
    if f.exists():need(f.read_bytes()==body,"new snapshot name required "+str(f))
    else:
        with f.open("xb") as stream:stream.write(body)

def export(data,meta):
    output=OUT/("geometry_L_burst" if meta["temporal"] else "geometry_L_single")
    output.mkdir(exist_ok=True)
    s=io.StringIO()
    out=csv.writer(s,lineterminator="\n")
    out.writerow(["trial","group","case","train_shape","z_mm","pitch_deg","yaw_deg","L_mm","W_mm","H_mm","est_L","est_W","est_H","eL_pct","eW_pct","eH_pct","eV_pct","valid","passed","publishable","reject","veto","ms"])
    for (v,g),rows in data.items():
        for r in rows:
            out.writerow([v,g,r["index"],r["scene"],r['z'],r['pitch'],r['yaw'],*r['truth'],*r.get('pred',[None]*3),
                          *r.get('err',[None]*4),int(r['valid']),int(r['passed']) if g!="mesh" else None,
                          int(r["release"]) if v!="matched_joint" else None,r.get('reason'),",".join(r.get("fit",{}).get("veto",[])),r['ms']])
    save_if_same(output/"predictions.csv",s.getvalue().encode('utf-8-sig'))
    meta["csv"]=sha(output/"predictions.csv")
    save_if_same(output/"manifest.json",json.dumps(meta,indent=2,sort_keys=True).encode())
    return "../"+output.relative_to(ROOT).as_posix()

def report(data,meta,location):
    hdr=["场景","求解器","总数","可求解","数值达标","放行","放行且达标","误放","达标未放","中位 ms"]
    single=[hdr]
    breakdown=[hdr]
    variants=[["求解器",*map(FAMILY.get,CAMERA)]]
    compare=[["组别","加参照相对单帧，转好 / 转坏","旧 V7 → 单帧，转好 / 转坏","H2 → J，转好 / 转坏","K → L，转好 / 转坏"]]
    reasons=[["组别","角度","距离","L 超限","W 超限","H 超限","V 超限","误放编号","拒发原因"]]
    detail=[["场景","求解器","有效数","P50 绝对误差 %","P90 绝对误差 %","有符号中位误差 %"]]
    for g in (*CAMERA,"exact","mesh"):
        for v in BASIC+(("l",) if g in CAMERA else ()):
            rows=data[v,g]
            q=stats(rows)
            if g!="mesh":single.append(by(rows,v,FAMILY[g]))
            detail.append([FAMILY[g],TITLE[v],q["valid"],fmt(q["p"][0] if q["valid"] else None),fmt(q["p"][1] if q["valid"] else None),fmt(q["signed"])])
            if g not in CAMERA or v not in ("lsingle","l"):continue
            for z in sorted(set(r['z'] for r in rows)):
                sub=[r for r in rows if r["z"]==z]
                breakdown.append(by(sub,v,f"{FAMILY[g]} {z/1000:g} m"))
                for pitch in (23.5,65.):
                    p=[r for r in sub if r["pitch"]==pitch]
                    need(len(p)==10 and all(r["valid"] for r in p),"incomplete stratum")
                    flags=(np.abs([r["err"] for r in p])>=LIMITS[z]).sum(axis=0)
                    bad=[str(r["index"]) for r in p if r["release"] and not r["passed"]]
                    veto=Counter(reason for r in p for reason in r["fit"]["veto"])
                    reasons.append([f"{FAMILY[g]} {v}",pitch,f"{z/1000:g} m",*flags,",".join(bad) or "—",
                                    "、".join(f"{k}×{n}" for k,n in veto.items()) or "—"])
        if g in CAMERA:compare.append([FAMILY[g],*[pairing(data[a,g],data[b,g]) for a,b in (("lsingle","l"),("base","lsingle"),("h2","j"),("k","l"))]])
    for v in ("h2","j","lsingle","k","l"):
        variants.append([TITLE[v],*[f"{stats(data[v,g])['ok']} / {stats(data[v,g])['good']} / {stats(data[v,g])['bad']}" for g in CAMERA]])
    out=["# V9 几何开发实验与真机适用边界",
         "**当前选择继续保留工作站默认路线，V9 只作研究候选。** 对 40 个周期纹理远距视图，加独立空桌后有 38 个数值达标，其中 37 个获准发布，误放 0 个。同一方案在 40 个非周期纸面视图中误放 2 个，40 个近距 VGA 视图中误放 3 个。原姿态 OBJ 的有效覆盖仍弱。这里没有新 OV5640 实拍或新盲测成绩。",
         "## 数据如何映射",
         "1. [mOSD 实测点云及既有留出评测](V7_EXTERNAL_AND_REAL_BENCHMARK.md)独立核查桌面识别与前景提取。这里的开发对照只取 Parcel3D train 的 10 个样本，不读取另两套留出数据、实拍包或 blind_eval。",
         "2. 原姿态 OBJ 按原场景相机标定和位姿投影，用模型最低点作虚拟支撑面，模拟基线 30.4 mm 的右眼，按射线交点直接得到 Q6。原场景没有实测双目背景，不能按统一距离档判通过。",
         "3. 控制实验仅取同一批训练箱的三边比例，等比例缩至最大边 150 mm，偏航随样本变化。相机俯角 23.5° 或 65°，轴向距离 0.5 / 1 / 2 / 3 m。VGA 和 720p 的假设焦距分别为 586 与 1172 px，B=30.4 mm。理想对照的深度由射线量化，三个纹理组均从图像经 AD-Census、SGM、ZNCC11 的 D96 Q6 软件黄金模型得到视差。纸面组是带轻微左右增益差、读出噪声的合成纹理，名称 photo 不表示实拍。不同视图重复使用相同形状和纹理生成过程，结果只代表开发表现。",
         "4. 计量器只能看校正左右图、Q6、标定、可选置信度和另行渲染的空桌图。标注尺寸、姿态、掩码和距离只用于生成输入或评分。空桌实验使用同机位合成背景和独立增益、黑电平及噪声。现场 empty_ref 仍专用于独立核验。",
         "## 逐项比较",
         "每例 L / W / H / V 四项相对误差绝对值都须严格低于距离阈值，分别为 1% / 1.5% / 2% / 3%。拒测保留在总数内。误放指放行后任一项越界。joint_H 无对应发布门控。时间只含主机求解，排除视差、采集和传输，部分实验与其他任务并行，不能当作板端 FPS。",
         tabulate(single),"### 各距离的 V9 对照",tabulate(breakdown),
         "### 各开发阶段",
         "每格按数值达标 / 放行且达标 / 误放列出，每组 40 个。H2、J、K、L 是历史代码快照，多项实现同步改变。L 的单帧与加空桌对照固定相同五个几何模块和同一输入缓存，可直接配对。",tabulate(variants),tabulate(compare),
         "### 误差分布",
         "每格依次为 L / W / H / V。仅对有数值的样本统计，覆盖下降会造成幸存者偏差。例如原姿态 OBJ 中，V9 仅能求解 3/10，joint_H 有 8/10。",tabulate(detail)]
    nominal=[json.loads(row) for row in (OUT/"nominal_a01/cases.jsonl").read_text(encoding="utf8").splitlines()]
    table=[["编号","类别","标注 H mm","网格 Y 跨度 mm","双目最小余边 px","原 OBJ 上的 V9","规则箱 joint_H","规则箱 V7","规则箱 V9"]]
    def peak(y):return f"{max(map(abs,y['err'])):.2f}%" if y["valid"] else y.get("reason","拒测")
    for row in nominal:
        table.append([row["index"],row["category"],f"{row['truth'][2]:.1f}",f"{row['mesh_height']:.1f}",f"{row['margin_px']:.1f}",peak(data["lsingle","mesh"][row["index"]]),*[peak(row["methods"][m]) for m in BASIC]])
    out+=["## 原始网格与标注长方体分开诊断",
          "只用于生成对照图的相机坐标八角点按原 K 投影，另绘虚拟右眼和与名义底面相切的桌面。未对原 OBJ 做修型或改分。每行最后四列是最大绝对相对误差（含 V）或拒测原因。",
          tabulate(table),
          f"角点重投影与标注二维坐标偏差最大 {max(n['projection_px'] for n in nominal):.4f} px，边长与标注差最大 {max(n['dimension_residual_mm'] for n in nominal):.3f} mm。9 组完整入画的规则箱均可由 V7 和 V9 解出。编号 6 原本就出画，保留在总数内。原 OBJ 上有 6 组因双眼轮廓不足而拒测。其余 3 组虽能算出数值，最大误差均超过 9%。轮廓证据、形变、真实网格与标注箱的方向和接触面都有影响，不能把总差值解释为单一因素，更不能根据标注修正实测高度。[对照逐例数据](../verification/board_test_kit/results_v9/nominal_a01/cases.jsonl)"]
    if meta["temporal"]:
        tbl=[hdr]
        delta=[["条件","相对对应单帧，转好 / 转坏","相对单帧净达标变化","相对单帧误放变化","P90 绝对误差 %，L / W / H / V"]]
        for v in ("lsingle","lpre_single","lpost_single","l","lpre","lpost"):
            rows=data[v,"photo"]
            tbl.append(by(rows,v,"纸面合计"))
            for z in (2000,3000):tbl.append(by([r for r in rows if r["z"]==z],v,f"{z//1000} m"))
            if v in TEMP:
                a=data["lsingle" if v.endswith("single") else "l","photo"]
                old,q=stats(a),stats(rows)
                delta.append([TITLE[v],pairing(a,rows),f"{q['ok']-old['ok']:+d}",f"{q['bad']-old['bad']:+d}",fmt(q["p"][1])])
        bb=read(CACHE/"bursts_train/batch01/manifest.json")["rows"]
        md=np.max([x["motion"] for x in bb],axis=0)
        out+=["## 八帧静态实验",
              f"同一 40 个纸面视图各 8 对。首帧逐像素匹配单帧缓存，后 7 帧只改变独立读噪。最大相位位移 {md[0]:.3f} px，最大局部残差 {md[1]:.2f} 灰度级。未模拟滚动快门、机械抖动、照明频闪与目标运动。",
              "匹配前方案对 8 对图逐像素去最大最小后均值，再做一次完整匹配。匹配后方案独立匹配 8 帧，用有效视差上中位数，至少 6 帧在 ±16 个 Q6 码内且末帧必须同意，置信度来自末帧。两者计量阶段都用相同的去极值灰度对。匹配前后采用不同置信度，不能单独归因于中位数。",tabulate(tbl),tabulate(delta), "无参照时，匹配前融合的数值达标数从 26 升至 31，误放从 10 降至 6。匹配后融合仍为 26，误放 11。带参照时，匹配前融合仅多 1 个达标，误放从 2 升至 4。优先研究受运动门控的匹配前融合。当前证据不支持默认开启任一路径。"]
    else:out+=["## 八帧静态实验","本快照仅含单帧。"]
    out+=["## 超差与门控排查","每行 10 个视图，单个样本可有多维超差或多个门控原因。编号为原组内零起始序号。lsingle 表示无参照，l 表示另加空桌。",tabulate(reasons),
          "## 下一步",
          "优先检查低纹理纸面、薄边、浅俯角和过度自信的发布门。理想视差仍有失败，因此像素精度与最终尺寸质量须独立验收。现场先按[实拍交接单](OV5640_REAL_CAPTURE_NEXT.md)采同分辨率棋盘与开发箱，再冻结新版本。不得用历史留出或新盲测回调参数。",
          "### 追溯",f"[全部逐例预测与误差 CSV]({location}/predictions.csv) · [输入、代码与结果 SHA-256]({location}/manifest.json) · [V9 内核与校正](V9_SILICON_EVIDENCE.md)",
          "报告生成器逐项核对开发输入缓存、独立参照、求解器快照、场景编号和标签一致性，从三边重新计算误差与通过数。表格不调用任何计量器或盲测程序。置信度与放行条件未经独立真机校准。"]
    return "\n\n".join(out)+"\n"

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--single-only",action="store_true")
    ap.add_argument("--check",action="store_true",help="verify tables without writing")
    a=ap.parse_args()
    data,meta=load(not a.single_only)
    pos=export(data,meta) if not a.check else "."
    body=report(data,meta,pos)
    if not a.check:
        (ROOT/"docs/V9_DEVELOPMENT_BENCHMARK.md").write_text(body,encoding="utf8")
    print("PASS",len(data),"series",sum(map(len,data.values())),"predictions",len(body),"chars",pos)
if __name__=="__main__":main()
