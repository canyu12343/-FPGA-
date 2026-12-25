"""Render every existing TRAIN wire pair. No rankings, no live hardware."""
import sys,re,html
from train_io import ROOT,OUT,SIM,get,catalog,image,sha,require,Path,stamp,dump
from review_v10 import sources,bundle,write,VERSION
from guard_trial import signature
from rebuild_v10 import compare
from verify_guard import comparable

def page(rows):
    layout="""<!DOCTYPE html>
<html lang="zh-CN"><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none';img-src data:;style-src 'unsafe-inline';base-uri 'none'">
<title>OmniStereo · 开发集三维复核</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f3f6f7;color:#173945;font:14px/1.6 "Microsoft YaHei UI",sans-serif}
main{max-width:1140px;margin:30px auto;padding:0 24px}header,section,a,footer,nav{display:flex;justify-content:space-between;align-items:center;gap:18px}
header{border-bottom:1px solid #cedbdd;padding-bottom:16px}header strong{font:700 20px "Segoe UI",sans-serif}
small,footer{font-size:12px;color:#607983}b{font-weight:600}code,.num{font:600 15px Consolas,monospace}h1{font-size:25px;margin:24px 0 4px}
p{color:#566f7c;margin:4px 0 20px}i{color:#1c6f68;background:#e3f2ee;padding:3px 11px;border-radius:6px;font-size:12px;font-style:normal}
section{display:block;background:white;border-radius:12px;border:1px solid #d7e1e6;overflow:hidden}
a,nav{display:grid;grid-template-columns:.6fr 1.8fr 1.05fr 1fr .86fr 1.4fr 1.28fr .7fr;gap:8px;align-items:center;padding:11px 18px}
nav{color:#d2e6ec;background:#163847;font-size:12px}a{text-decoration:none;color:#244653;border-top:1px solid #ebeff1}a:hover{background:#eaf8f5}
.fail{color:#ab5726}.ok{color:#187569}.view{color:#11776b;text-align:right}footer{padding:14px 0;flex-wrap:wrap}
@media(max-width:820px){a,nav{grid-template-columns:.55fr 1.6fr .8fr .9fr .6fr}a>*:nth-child(4),a>*:nth-child(5),a>*:nth-child(6),nav>*:nth-child(4),nav>*:nth-child(5),nav>*:nth-child(6){display:none}}
@media(max-width:560px){main{padding:0 10px;margin-top:18px}a,nav{padding:11px 8px;gap:4px;font-size:12px}code,.num{font-size:12px}header small{display:none}h1{font-size:20px}}
</style>
<main><header><strong>OmniStereo　<small>PG200　/　几何复核 10.5</small></strong><i>开发集模拟 · 非实拍</i></header>
<h1>双目深度与可见表面</h1>
<p>完整收录 12 组 VGA 协议样本，包括远距超差与平面干扰。点击任一行查看可旋转点云，切换网格，追溯原始 Q6 像素。</p>
<section><nav><span>编号</span><span>场景</span><span>参考距离</span><span>观测点</span><span>三角面</span><span>尺寸来源</span><span>最大相对误差</span><span></span></nav>"""
    parts=[layout]
    for r in rows:
        folder=r["folder"]
        require(re.fullmatch(r"wire_[0-9]{3}",folder),"bad gallery link")
        fields=[r["i"],r["title"],f'{r["z"]/1000:g} m',f'{r["vertices"]:,}',f'{r["faces"]:,}',r["kind"],r["error"],"查看 →"]
        klass=["num","","","num","num","",r["state"],"view"]
        parts.append(f'<a href="./{folder}/view.html">'+
                     "".join(f'<span class="{c}">{html.escape(t)}</span>' for t,c in zip(fields,klass))+"</a>")
    parts.append("""</section><footer>最大相对误差取长、宽、高、体积四项中最大值。参考距离与误差仅用于事后评分。<span>单帧 · 不代表实物精度或板上帧率</span></footer></main></html>""")
    return "\n".join(parts).encode("utf8")

def build(name=None):
    check=name is not None
    if not check:name="gallery_"+stamp()
    require(re.fullmatch(r"gallery_\d{8}_\d{6}_\d{6}",name),"bad identifier")
    dest=OUT/name
    if not check:dest.mkdir(parents=True,exist_ok=False)
    require(not dest.is_symlink() and dest.resolve().parent==OUT.resolve(),"wrong path")
    pred=get(SIM/"guarded_a.json")
    require(pred["sources"]==signature() and pred["train_only"] and not pred["physical"],"prediction was changed")
    loc=get(SIM/"refit_vga_a.json")["data"]
    snapshots=sources()
    a,meta=catalog()
    keys=sorted([k for k,x in meta.items() if x["key"][0]=="wire"],key=int)
    require(len(keys)==12,"protocol coverage")
    records={}
    print(dest,flush=True)
    for k in keys:
        item=a[k]
        rel=dest/f"wire_{int(k):03}"
        record=bundle(rel,image(item["raw"]),item["cal"],dict(scope="train",index=k,wire=True),check)
        info=get(rel/"review.json")
        require(info["inputs_sha"]==item["raw"] and not info["official_measurement"] and
                not compare(info["position"],loc[k]) and
                not compare(comparable(info["shape"]),comparable(pred["data"]["vga"][k])),"raw replay mismatch")
        records[k]=record
        print(k,record["route"],record["vertices"],record["faces"],flush=True)
    # All per-sample estimates are complete before reading scored labels.
    report=get(SIM/"guarded_scores.json")
    require(report["input"]==sha(SIM/"guarded_a.json"),"scoring provenance")
    scores={r["i"]:r for r in report["data"]["vga"]["rows"]}
    rows=[]
    for k,r in records.items():
        t=scores[k]
        kind={"diagnostic":"诊断拟合","unresolved":"未出尺寸","v9_retained":"原判定"}[r["geometry"]]
        title={"carton":"纹理纸箱","white":"浅色箱体","near_vga":"近距箱体","far_vga":"远距箱体"}[meta[k]["key"][1]]
        if not t["box"]:
            require(not r["vertices"] and r["geometry"]=="unresolved","flat foreground")
            title,error,state="平面干扰","已拒绝","ok"
        elif "now" not in t:error,state="未出数",""
        else:
            error=f'{t["now"]["max_pct"]:.2f}%'
            state="ok" if t["now"]["good"] else "fail"
            if state=="fail":error+=" 超差"
        rows.append(dict(i=k,title=title,kind=kind,z=t["z"],error=error,state=state,**r))
    require(snapshots==sources(),"code changed")
    manifest=dict(version=VERSION,train_only=True,physical=False,rows=rows,sources=snapshots,
                  builder=sha(Path(__file__)),score=sha(SIM/"guarded_scores.json"),
                  index=write(dest,"index.html",page(rows),check))
    require({p.name for p in dest.iterdir()}=={r["folder"] for r in rows}|{"index.html"}|
            ({"index.json"} if check else set()),"unlisted output")
    print("PASS",write(dest,"index.json",dump(manifest),check),flush=True)
if __name__=="__main__":build(*sys.argv[1:])
