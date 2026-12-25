"""All 80 TRAIN frames, including misses and exceeding errors. No sensor I/O."""
from rtl_geometry_v10 import (Path,ROOT,OUT,get,sha,np,sys,re,load,one,hashlib,require,
                              verify_measurements,encode,digest,stamp)
from mesh_topology_v10 import checks
from review_v10 import TEMPLATE,FIELDS,picture,safe_json,write,dump
from score_core_pairs import summarize
import base64,html
HERE=Path(__file__).parent
INDEX=HERE/"rtl_index.html"

def template():
    txt=TEMPLATE.read_text(encoding="utf-8")
    def edit(a,b):
        nonlocal txt
        require(txt.count(a)==1,"unexpected template content "+a)
        txt=txt.replace(a,b)
    edit("VGA / D96 / Q6","720p / D96 / Q6")
    edit("开发集模拟 · 非实拍","TRAIN · RTL 仿真")
    edit("TRAIN　/　样本 ","样本 ")
    edit('class="brand">OmniStereo</span>', 'class="brand"><a style="color:inherit;text-decoration:none" href="../index.html">‹ OmniStereo</a></span>')
    edit("双目原图","核输出左右图")
    edit("let win=[[0,0,640,480],[0,0,640,480]];", "let win=[[0,0,1280,720],[0,0,1280,720]];")
    edit("const bb=pos?.box||[0,0,639,479],","const bb=pos?.box||[0,0,1279,719],")
    edit("Math.min(640,Math.max","Math.min(1280,Math.max")
    edit(")*1.22):640;",")*1.22):1280;")
    edit("Math.min(480,width*7/9)","Math.min(720,width*7/9)")
    edit("0,640-width","0,1280-width")
    edit("0,480-height","0,720-height")
    edit('const s=el(i?"right":"left"),h=s.getContext("2d")',
         'const s=el(i?"right":"left");s.height=Math.round(s.width*height/width);const h=s.getContext("2d")')
    edit('<div class="row title">','<div class="row title">')
    edit('<div class="wrap">','<div id="score" style="font-size:13px;color:#516b78;margin:0 0 12px;">__RESULT__</div><div class="wrap">')
    return txt

def measured(t,key):
    r=t[key]
    if not r["localized"]:return "未定位","lost"
    mm=r["surface_mm"]
    return f"{mm:.2f} mm","ok" if mm<=10. else "bad"

def tags(result):
    t=result["rtl"]
    m=t.get("reviewed")
    raw,state=measured(t,"now")
    if m:
        size="ok" if m["good"] else "bad"
        error=f'{m["max_pct"]:.2f}% '+('达标' if m["good"] else '超差')
    else:size,error="lost","未出尺寸"
    original=measured(t,"previous")[0]
    quick=measured(t,"fast")[0]
    target="纹理" if result["material"]=="carton" else "浅色"
    require(result["material"] in ("white","carton") and result["z"] in (2000,3000),"group")
    no=f'{result["seq"]:02}'
    avg=t["depth"]["mae"]
    mae="—" if avg is None else f"{avg:.3f} px"
    label=f'{no}　{target}'
    dist=f'{result["z"]//1000} m'
    values=[label,dist,mae,original,quick,raw,f'{t["topology"]["triangles"]:,}',error,'查看 ›']
    columns=['','','','','',state if state!="lost" else 'dull','',size if size!="lost" else 'dull','']
    path=f"f_{no}"
    content=''.join(f'<span class="{c}">{html.escape(s)}</span>' for s,c in zip(values,columns))
    line=(f'<a class="row" href="{path}/view.html" data-range="{result["z"]}" data-material="{result["material"]}"'
          f' data-point="{state}" data-shape="{size}">{content}</a>')
    sub=f"{target}纸箱　{dist}　　 目标视差 MAE　{mae}　　 原定位　{original}　　 快速　{quick}　　 复核　{raw}　　 尺寸　{error}"
    return path,line,sub

def totals(s):
    values=[("框交并比 ≥ 0.5",s["now"]["localized"],"复核定位"),
            ("表面质心 ≤ 10 mm",s["now"]["within10"],f'原定位 {s["previous"]["within10"]} 帧'),
            ("尺寸与体积同时达标",s["shape"]["now"]["ok"],"仅限开发集"),
            ("具有邻接网格",s["topology"]["scenes"],"仅连接 Q6 实测点")]
    return ''.join(f'<div><small>{k}</small><b>{n} / 80</b><span>{p}</span></div>' for k,n,p in values)

def episode(page,dst,folder,source,result,samples,cam,check):
    j=source["seq"]
    g=source["geometry"]
    l,r,q,c=samples
    require(j==result["seq"] and digest(samples)==g["raw"],"input frame mismatch")
    path=folder/f"mesh_{j:03d}.npz"
    require(sha(path)==source["arrays"],"mesh mismatch")
    with np.load(path,allow_pickle=False) as p:v,w,ok,ids=[p[k] for k in ("v","w","strict","ids")]
    if len(v):verify_measurements(v,l,q,c,cam)
    checks(v[ok],ids,l.shape)
    index,line,note=tags(result)
    require(len(v)==g["n"] and ok.sum()==g["strict"] and len(ids)==g["faces"]==result["rtl"]["topology"]["triangles"]
            and bool(len(w))==g["weighted"] and (not ok.any() or len(w)==len(v)),"invalid display")
    if len(w):
        require(np.allclose(w@v["xyz"].astype(float),g["position"]["position"]["xyz_mm"],atol=1.e-5,rtol=8.e-8),
                "position inconsistent")
    rec=dict(context=dict(scope="train_rtl",index=j),field_verified=False,official_measurement=False,
             camera=cam,position=g["position"],shape=g["reviewed"],support_model=g["model"],
             inputs_sha=g["raw"],weighted=g["weighted"],raw_vertices=len(v),
             display_vertices=g["strict"],triangles=len(ids),units="mm",frame=source["source"])
    require(not rec["shape"]["field_verified"],"field verification not performed")
    w0=np.zeros(len(v),FIELDS)
    if len(w):w0["weight"]=w
    w0["level"]=ok
    def encode64(a):return base64.b64encode(a.tobytes()).decode("ascii")
    payload=dict(info=rec,left=picture(l),right=picture(r),v=encode64(v),selection=encode64(w0),
                 triangles=encode64(np.flatnonzero(ok)[ids].astype("<i4")))
    output=page.replace("__RESULT__",html.escape(note)).replace("__OBSERVATION__",safe_json(payload)).encode("utf8")
    ply=encode(v[ok],ids)
    require(hashlib.sha256(ply).hexdigest()==g["ply"],"unexpected export")
    files={"view.html":output,"review.json":(dump(rec)+"\n").encode("utf8")}
    if ok.any():files["surface.ply"]=ply
    path=dst/index
    if not check:path.mkdir()
    require(path.resolve().parent==dst and not path.is_symlink(),"bad case path")
    fingerprint={k:write(path,k,b,check) for k,b in files.items()}
    require({x.name for x in path.iterdir()}==set(files),"extra output")
    return index,line,fingerprint

def sources():
    return {p.name:sha(p) for p in (Path(__file__),TEMPLATE,INDEX,HERE/"score_core_pairs.py",
                                   ROOT/"software/host_pc/review_v10.py")}

def build(trial,name=None):
    check=name is not None
    if not check:name="rtl_gallery_"+stamp()
    require(re.fullmatch(r"rtl_gallery_\d{8}_\d{6}_\d{6}",name),"unknown archive")
    core,folder,idx,rows=load(trial)
    scores=OUT/(trial+".json")
    scored=get(scores)
    pin=get(OUT/(core.name+".json"))["samples"]
    sig=sources()
    require(scored["train_only"] and not scored["physical"] and not scored["board"] and scored["trial"]==trial
            and scored["prediction"]==sha(folder/"index.json") and scored["run"]==core.name and
            scored["scorer"]==sig["score_core_pairs.py"] and scored["receipt"]==sha(OUT/(core.name+".json"))
            and len(scored["rows"])==80,"unknown scoring")
    summary=summarize(scored["rows"])
    require(summary==scored["summary"]["all"],"scoring mismatch")
    output=OUT/name
    if not check:output.mkdir()
    require(not output.is_symlink() and output.resolve().parent==OUT.resolve(),"invalid output")
    print(output,flush=True)
    template_text=template()
    links=[]
    files={}
    for j,t in enumerate(scored["rows"]):
        require(idx["rows"][j]["key"]==t["i"] and t["seq"]==j+1,"scoring order")
        tag,row,f=episode(template_text,output,folder,rows[j],t,*one(core,idx,pin[j]),check)
        links.append(row)
        files[tag]=f
        if (j+1)%20==0:print(j+1,flush=True)
    page=INDEX.read_text(encoding="utf8").replace("__TOTALS__",totals(summary["rtl"])).replace(
         "__CASES__","\n".join(links)).replace("__HASH__",sha(scores))
    require({x.name for x in output.iterdir()}==set(files)|({"index.html","index.json"} if check else set())
            and sig==sources(),"changed resources")
    root=write(output,"index.html",page.encode("utf8"),check)
    meta=dict(train_only=True,physical=False,board=False,run=trial,files=files,score=sha(scores),viewer=sig,index=root)
    print("PASS",write(output,"index.json",dump(meta).encode("utf8"),check))

if __name__=="__main__":build(*sys.argv[1:])
