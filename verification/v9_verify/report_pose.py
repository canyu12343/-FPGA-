"""Verify TRAIN-only placement, confidence, geometry and temporal comparisons.
Recalculate dimensions, source identities and denominators before reporting.
This program never imports a solver, runs the matcher or opens a held-out sample.
"""
from pathlib import Path
from report_paths import published
import argparse,csv,io,json,hashlib,os,collections
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/"verification/board_test_kit/results_v9"
CACHE=ROOT/".sim_out/v9"
PACK=CACHE/"pose_train/pack01"
TRAIN=ROOT/"datasets_external/CubeRefine-R-CNN/data/train"
DOC=ROOT/"docs/V9_GEOMETRY_TRANSFER.md"
LIMITS={500:1.,1000:1.5,2000:2.,3000:3.}
LABELS={"carton":"印刷纸箱","white":"低纹理白盒"}
OTHER={"texture":"周期纹理 720p","photo":"非周期纸面 720p","near_vga":"周期纹理 VGA"}


def need(ok,msg):
    if not ok:raise ValueError(msg)
def read(p):return json.loads(p.read_text(encoding="utf8"))
def lines(p):return list(map(json.loads,p.read_text(encoding="utf8").splitlines()))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def rel(p):return os.path.relpath(p,DOC.parent).replace(chr(92),"/")


def load(d,basename="scenes.jsonl"):
    end=read(d/"complete.json")
    need(end["sources"]==sha(d/"sources.json") and end["records"]==sha(d/basename),"hash "+str(d))
    configs=read(d/"sources.json")
    for src,sig in configs.get("sources",configs).items():
        saved=d/Path(src).name
        if saved.is_file():need(sha(saved)==sig,"snapshot "+str(saved))
    result=lines(d/basename)
    if "n" in end:need(end["n"]==len(result),"row count")
    return result


def validate_inputs():
    gate=read(PACK/"complete.json")
    need(sha(PACK/"design.json")==gate["design"] and sha(PACK/"progress.jsonl")==gate["records"],"train packet")
    design=read(PACK/"design.json")
    need(sha(PACK/"placement_matrix.py")==design["sources"]["verification/v9_verify/placement_matrix.py"],"renderer")
    shapes={}
    for p in sorted(TRAIN.glob("*/annotations.json")):
        need(TRAIN.resolve() in p.resolve().parents and sha(p)==design["sources"][p.relative_to(ROOT).as_posix()],"train set")
        d=read(p)["annotations"][0]["pose"]["dimensions"]
        dims=np.r_[sorted([d["length"],d["width"]],reverse=True),d["height"]]
        shapes[p.parent.name]=dims*150./max(dims)
    need(len(shapes)==10,"shape count")
    ps=design["training"]
    need({(v["sample"],v["z"],v["pitch"]) for v in ps}==
         {(k,z,p) for k in shapes for z in LIMITS for p in (17.,37.)} and len(ps)==80,"design coverage")
    for t in ps:
        need(np.allclose(t["dims"],shapes[t["sample"]]) and abs(t["epiy"])<=.1 and
             .96<=t["gain"]<=1.04 and t["cam"]["baseline_mm"]==30.4,"camera design")
    made=lines(PACK/"progress.jsonl")
    need(len(made)==gate["n"]==160,"input count")
    bank={}
    burst={}
    extra={}
    for g in LABELS:
        one=[x for x in made if x["look"]==g]
        need(len(one)==80,"sample count")
        batch=CACHE/"pose_burst"/("mean01_"+g)
        group=load(batch,"progress.jsonl")
        for i,v in enumerate(one):
            file=PACK/f"{g}_{i:03d}.npz"
            need(v["index"]==i and v["filename"]==file.name and sha(file)==v["sha"] and not v["clipped"],"view SHA")
            sub=group[i]
            need(sub["index"]==i and sub["source"]==v["sha"] and sub["sha"]==sha(batch/f"pair_{i:03d}.npz"),"burst")
            with np.load(file,allow_pickle=False) as a:
                for j,k in enumerate(["left","right"]):
                    need(hashlib.sha256(a[k].tobytes()).hexdigest()==sub["files"][j][0] and len(set(sub["files"][j]))==8,"sensor")
                if g=="white":
                    with np.load(PACK/f"carton_{i:03d}.npz",allow_pickle=False) as x:
                        need(np.array_equal(x["ideal"],a["ideal"]),"different poses")
            bank[g,i]=(ps[i],v["sha"])
            burst[g,i]=sub
    for g in OTHER:
        d=CACHE/"optical_train"/g
        samples=read(d/"cases.json")["rows"]
        need(len(samples)==40,"control count")
        for i,r in enumerate(samples):
            need(r["info"]["scene"] in shapes and sha(d/f"view_{i:03d}.npz")==r["sha256"],"control file")
            extra[g,i]=r
    return bank,burst,extra


def validate_item(r,g,bank,burst,extra):
    i=r["index"]
    if g in LABELS:
        t,sig=bank[g,i]
        need(r["scene"]==t["sample"] and r["pitch"]==t["pitch"] and r["z"]==t["z"] and
             r["yaw"]==t["yaw"] and r["source"]==sig and r["truth"]==t["dims"],"label mismatch")
        if "burst" in r:need(r["burst"]==burst[g,i]["sha"],"burst mismatch")
    else:
        v=extra[g,i]
        need(v["sha256"]==r["source"] and v["info"]["truth"]==r["truth"] and
             v["info"]["z"]==r["z"] and v["info"]["scene"]==r["scene"],"control mismatch")
    if r["valid"]:
        dims=np.array(r["pred"])
        need(dims.shape==(3,) and dims[0]>=dims[1] and dims.min()>0 and np.isfinite(dims).all(),"bad dimensions")
        frac=dims/np.array(r["truth"])
        err=100*(np.r_[frac,np.prod(frac)]-1)
        need(np.allclose(err,r["err"],atol=1.e-8) and r["passed"]==bool(abs(err).max()<LIMITS[r["z"]]),"pass mismatch")
    else:need(not r["passed"] and not r["release"],"rejected but released")


def metrics(rows):
    release=[r for r in rows if r["release"]]
    good=sum(r["passed"] for r in release)
    n_pass=sum(r["passed"] for r in rows)
    valid=[r for r in rows if r["valid"]]
    a=np.abs(np.array([r["err"] for r in valid]))
    return dict(n=len(rows),valid=len(valid),passed=n_pass,published=len(release),good=good,bad=len(release)-good,
                p50=np.median(a,axis=0) if valid else None,
                p90=np.percentile(a.max(axis=1),90) if valid else None)


def format_metrics(rows,gated=True):
    r=metrics(rows)
    q=f"{r['published']} / {r['good']} / {r['bad']}" if gated else "—"
    med=" / ".join(f"{v:.2f}" for v in r["p50"]) if r["valid"] else "—"
    high=f"{r['p90']:.2f}" if r["p90"] is not None else "—"
    return f"{r['n']}|{r['valid']}|{r['passed']}|{q}|{med}|{high}|"


def collect():
    bank,burst,extra=validate_inputs()
    runs={}
    records=[]
    def add(g,key,folder,method):
        name=OUT/folder
        chunk=[v for v in load(name) if v["method"]==method]
        need([r["index"] for r in chunk]==list(range(80 if g in LABELS else 40)),"incomplete predictions "+str(name))
        for r in chunk:
            validate_item(r,g,bank,burst,extra)
            records.append([g,key,r["index"],r["scene"],r["z"],r["pitch"],r["yaw"],*r["truth"],
                *r.get("pred",[""]*3),*r.get("err",[""]*4),int(r["valid"]),int(r["passed"]),int(r["release"])
                if method not in ("joint_H","solid") else "",r.get("reason"),",".join(r.get("veto",[])),
                r["source"],r.get("burst"),folder])
        runs[g,key]=(chunk,name)
    for g in (*LABELS,*OTHER):
        add(g,"M","paired_m01_"+g,"m")
        add(g,"N","faces_n01_m_"+g,"faces")
        add(g,"O","facet_o01_"+g,"facet")
        add(g,"P","projection_p02_"+g,"projection")
        if g in LABELS:
            for k in ("joint_H","v7","ideal"):add(g,k,"paired_m01_"+g,k)
            add(g,"M8","burst_a01_"+g,"m")
            add(g,"P8","burst_a01_"+g,"projection")
            add(g,"S","solid_s03_"+g,"solid")
            add(g,"N-ideal","faces_n01_ideal_"+g,"faces")
    for k in ("s01","s02","s03"):add("carton",k,"solid_"+k+"_ideal","solid")
    return runs,records,bank,burst


def performance(rows):
    need(all(x["used"]<=x["pixels"] and 0<=x.get("within_010",0)<=x["used"] for x in rows),"support counts")
    area=[x for x in rows if x["pixels"]]
    values=[x["q50"] for x in area if x["used"]>=10]
    coverage=np.median([x["used"]/x["pixels"] for x in area])
    sharp=np.median([x.get("within_010",0)/x["pixels"] for x in area])
    return f"{len(area)} / {len(values)}|{100*coverage:.1f}|{100*sharp:.1f}|{np.median(values):.4f}|"

def make_report(runs,records,bank,burst):
    out=OUT/"transfer01"
    mrow=["|输入和方法|总数|有数值|四项达标|放行 / 正确 / 错误|L / W / H / V 中位绝对误差 %|最大项 P90 %|",
          "|---|---:|---:|---:|---:|---:|---:|"]
    r=lambda g,k:runs[g,k][0]
    def row(g,key,label):
        vals,folder=runs[g,key]
        name=f"[{label}]({rel(folder/'scenes.jsonl')})"
        return f"|{name}|"+format_metrics(vals,key not in ("S","s01","s02","s03","joint_H"))
    s=["# V9 外部训练样本到双目计量的迁移验证","",
       "**结论是保留 V7.1 默认工作站，继续把 V9 作为开发候选。** 仅用训练箱体比例和人工生成的相机观测，未使用新相机照片、mOSD test、Parcel3D validation 或合成盲测。这一轮没有可用于宣称 95% 通过率的证据。","",
       "## 输入边界","",
       "1. Parcel3D train 的 10 个箱体采用标注三边比例，将最大边缩至 150 mm。每个形状有四个距离和两个俯角，共 80 种摆放。每种摆放分别渲染印刷纸箱和低纹理白盒。两组理想 Q6 数组逐像素相同，因此纯视差对照只计 80 次。","",
       "2. 0.5 m 与 1 m 用 VGA 和假定 fx=586 px，2 m 与 3 m 用 720p 和假定 fx=1172 px。B=30.4 mm。视角为 17° 和 37°，另有随机偏航、偏心、主点差 0.1875 px、垂直偏差 ±0.1 px、左右增益差、面间明暗、4×4 面积采样、光学模糊、读出噪声和灰色 RGB565 量化。与真实传感器的畸变、曝光、色彩、锐化和运动仍有差异。","",
       "3. 单帧使用 160 对合成左右图。静态实验共 1,280 对，首对与前述单帧完全相同。相机、光照、姿态、纹理与曝光不变，仅重新采样读出噪声。先按眼做八帧算术平均，再经过 D96 Q6 的 AD-Census、SGM 和 ZNCC11 软件参考。不是 1,280 个独立场景，也不是 FPGA 实板帧率。","",
       "4. 计量器只接收左右图、视差、置信位和相机标定。理想视差只作另列的受控替换，真实边长、掩码与位姿只用于造数据和评分。长宽按水平长短边排序，高度垂直桌面，体积三边相乘。L/W/H/V 的绝对相对误差须同时严格低于 1% / 1.5% / 2% / 3%。拒测留在分母，误差分位数仅含有数值的样本。","",
       f"[生成条件]({rel(PACK/'design.json')})　[逐例预测及拒测]({rel(out/'predictions.csv')})　[支持面实测点云](V9_SUPPORT_TRANSFER.md)　[前一轮原始 OBJ 与单帧开发对照](V9_DEVELOPMENT_BENCHMARK.md)","",
       "## 先隔离深度误差","",
       "S 用三维长方体的进入面、离开面在逆深度域形成半空间约束，同时约束轮廓内外像素。只输入视差，不利用图像纹理。该方法只用于定位问题，不向界面发布测量。三次实验完整列出，第二次把量化阈值提前带入初值迭代后收敛性变差，第三次改在连续解附近作有限修正。","",
       *mrow,row("carton","s01","S1 理想 Q6 连续解"),row("carton","s02","S2 理想 Q6 全程区间"),
       row("carton","s03","S3 理想 Q6 末级区间"),row("carton","S","S3 纸箱匹配 Q6"),row("white","S","S3 白盒匹配 Q6"),""]
    missed=[x for x in r("carton","s03") if not x["passed"]]
    for x in missed:
        s+=[f"- 理想对照仍有遗漏。场景 {x['index']}，{x['z']} mm，真高 {x['truth'][2]:.2f} mm。"
            +("四项有符号误差为 "+" / ".join(f"{v:+.3f}%" for v in x["err"])+"。" if x["valid"] else str(x.get("reason")))]
    s+=["","同一几何模型换成真实匹配流程的合成视差后明显下降。错误来自匹配边界膨胀、失配、窄顶面可观察性和几何模型之间的共同作用。不能从理想输入的成绩推断硬件测量精度。","",
        "## 哪些像素值得信任","",
        "下表只用于事后评分。顶面和侧面来自渲染光线相交的面编号，外缘是到物体外侧距离不超过 5.5 像素的带状区域。原始有效需视差合法、raw_ok 置位、filled 清零。ZNCC 子集再要求精化位，后两项比率的分母均为整个区域。每场景先独立计算，再取中位数。误差列仅统计至少有 10 个可用像素的场景。","",
        "|材质|区域|处理|非空 / 可估误差场景|有效像素 %|误差 <0.10 px 占比 %|典型绝对误差 px|",
        "|---|---|---|---:|---:|---:|---:|"]
    single=load(OUT/"confidence_trained01")
    need(len(single)==len({(x["appearance"],x["index"],x["region"],x["subset"]) for x in single})==3200,"confidence grid")
    for v in single:need(v["source"]==bank[v["appearance"],v["index"]][1],"score source mismatch")
    for g,tag in LABELS.items():
        for region,label in (("rim","外缘"),("roof","顶面内部"),("side","侧面内部")):
            for mode in ("raw","refined","mean"):
                if mode=="mean":
                    sub=[x for i in range(80) for x in burst[g,i]["samples"] if x["region"]==region and x["subset"]=="raw"]
                else:sub=[x for x in single if (x["appearance"],x["region"],x["subset"])==(g,region,mode)]
                need(len(sub)==80,"coverage")
                s.append(f"|{tag}|{label}|"+{"raw":"单帧原始有效","refined":"单帧 ZNCC 子集","mean":"8 帧均值后原始有效"}[mode]+"|"+performance(sub))
    s+=["","## 参数与算法比较","",
        "- M 为无空桌的双目轮廓条带统计，求解六个刚体参数和模糊量。N 用多个可见面分别建模明暗，并加入视差残差。O 按当前可见面估计每条外边的对比度和空间协方差。N、O 共享 M 的提案，提案失败仍计失败。",
        "- P 从桌面上投影轮廓的支撑函数直接联合初始化高度、旋转和水平尺寸，再用两眼的条带与顶面观测修正。它摆脱了用不稳定高度分位数初始化的依赖，但低对比度和印刷线会破坏初始轮廓。",
        "- 数值通过与放行分开。放行栏依次给出允许显示、其中正确、其中错误的数量。拒测不能算通过。候选使用各自的内部诊断门槛，放行数不代表最终产品门禁。joint_H 没有可比的发布判定。",""]
    for g,tag in LABELS.items():
        s+=["### "+tag,"",*mrow]
        for key,label in (("joint_H","joint_H"),("v7","V7 几何"),("M","M 单帧"),("M8","M 八帧均值"),
                          ("N","N 分面"),("O","O 分面条带"),("P","P 透视初始化"),("P8","P 八帧均值"),
                          ("ideal","M 理想 Q6"),("N-ideal","N 理想 Q6")):s.append(row(g,key,label))
        s.append("")
    s+=["### 分距离检查","",
        "|输入|方法|0.5 m|1 m|2 m|3 m|同图相对 M 新转对 / 变错|",
        "|---|---|---:|---:|---:|---:|---:|"]
    for g,label in LABELS.items():
        for key in ("joint_H","v7","M","M8","N","O","P","P8"):
            a=r(g,key)
            scores=[sum(x["passed"] and x["z"]==z for x in a) for z in LIMITS]
            delta=[int(i["passed"])-int(j["passed"]) for i,j in zip(a,r(g,"M"))]
            s.append(f"|{label}|{key}|"+"|".join(str(i)+"/20" for i in scores)+f"|{delta.count(1)} / {delta.count(-1)}|")
    s+=["","### 原控制场景的迁移损失","",
        "沿用同一批训练箱体、较规则的姿态和原先的图像，检查新改法会不会破坏原来已能处理的样本。","",*mrow]
    for g,tag in OTHER.items():
        for k in ("M","N","O","P"):s.append(row(g,k,k+" "+tag))
    s+=["","## 后续取舍","",
        "不把分面、透视初始化或 8 帧平均作为无条件替代。低纹理物体即使有清晰轮廓，也可能缺少独立顶面视差。边缘项给出的数字只作诊断，不能因看起来合理就放行。先用下周同一台相机的开发包检验标定、支撑面、顶面置信度和拒测比例。盲测保持隔离。","",
        f"已复核 {len(records):,} 条逐例预测及 3,200 项单帧区域统计。预先固定的两个旧合成种子结果仍以 [V7 原报告](V7_EXTERNAL_AND_REAL_BENCHMARK.md) 为准，未重新跑盲测。","",
        "~~~powershell","python -s -B -X utf8 verification/v9_verify/report_pose.py --check","~~~",""]
    return "\n".join(s)


def run(check):
    runs,records,bank,burst=collect()
    text=published(make_report(runs,records,bank,burst))
    f=io.StringIO()
    writer=csv.writer(f,lineterminator="\n")
    writer.writerow("appearance variant index shape z_mm pitch_deg yaw_deg L_mm W_mm H_mm estL estW estH errL_pct errW_pct errH_pct errV_pct valid passed release reject veto source_sha256 burst_sha256 evidence".split())
    writer.writerows(records)
    data=f.getvalue().encode("utf-8-sig")
    folder=OUT/"transfer01"
    result=folder/"predictions.csv"
    if check or result.exists():need(result.read_bytes()==data,"saved results differ")
    else:
        folder.mkdir(exist_ok=True)
        with result.open("xb") as fp:fp.write(data)
    if check:need(DOC.read_text(encoding="utf8")==text,"stale summary")
    else:DOC.write_text(text,encoding="utf8")
    print("PASS",len(records),"predictions, 160 single pairs, 160 static bursts, first pair exact",DOC)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--check",action="store_true")
    run(p.parse_args().check)

