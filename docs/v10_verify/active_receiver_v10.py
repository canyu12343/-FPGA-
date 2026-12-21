"""Open the explicitly selected diagnostic grid. Never program on launch.

Selection requires a successful physical programming log plus a matching
post-load stream. This is the last verified profile, not an assertion that
SRAM survived power loss. No probing another mode on error.
"""
from row_station import (ROOT,ARCHIVE,Path,sha,need,profile,dump,sys,re,os,json,argparse,
                         datetime,run as read_grid,audit as audit_grid)
import region_live_v10 as regions
import time
ACTIVE=ROOT/".sim_out/v10/active_grid_v10.json"

def image(bundle):
    need(re.fullmatch(r"wired_\d{8}_\d{6}_\d{3}",bundle),"programming evidence")
    p=ARCHIVE/bundle
    need(p.resolve()==p,"redirect")
    r=json.loads((p/"verified.json").read_text(encoding="utf-8-sig"))
    s=r["run"]
    need(re.fullmatch(r"camera_\d{8}_\d{6}_\d{6}_s[123]",s),"run")
    cert=json.loads((ARCHIVE/"timing"/(s+".json")).read_bytes())
    need(r=={k:v for k,v in cert.items() if k!="sta"} and r["pass_internal"] and
          not r["metric"] and r["private"] and r["port"]==52010,"unqualified")
    files=("scan.log","load.log","result.txt","verified.json","load.tcl","scan.tcl")
    logs={k:sha(p/k) for k in files}
    for k in ("scan.log","load.log"):
        txt=(p/k).read_bytes().decode("utf8","replace")
        need("cfg_scan_chain successfully" in txt and not re.search(r"(?m)^E:",txt) and
             len(re.findall(r"(?m)^Cable index ",txt))==len(re.findall(r"(?m)^PG2L200H\s*$",txt))==1,
             "wrong device")
    need("cfg_program successfully" in txt and "The done bit is 1" in txt and
         (p/"result.txt").read_text(encoding="utf-8-sig").strip().endswith(" "+s+" DONE=1"),"SRAM load")
    need((p/"scan.tcl").read_text().splitlines()==["cfg_scan_chain","exit"] and
         (p/"load.tcl").read_text().splitlines()==["cfg_scan_chain","cfg_assign_file -file {"+r["file"]+"}",
                                                     "cfg_program","exit"],"programmer commands")
    return r,logs

def build(bundle,receipt,full=False):
    r,logs=image(bundle)
    kind,s=r["mode"],r["run"]
    if kind=="row_diagnostic":
        need(re.fullmatch(r"rowwire_\d{8}_\d{6}_\d{6}",receipt),"grid evidence")
        grid=s
        cfg,_,m=profile(grid)
        auditor=audit_grid
    elif kind=="component_diagnostic":
        need(re.fullmatch(r"regions_\d{8}_\d{6}_\d{6}",receipt),"component evidence")
        cfg,_,m,grid,b=regions.load(s)
        need(b==r["sha"],"changed image")
        auditor=regions.audit
    else:raise ValueError("profile must be a qualified nonmetric row grid")
    folder=ARCHIVE/receipt
    need(folder.resolve()==folder,"session path")
    summary=folder/"summary.json"
    v=auditor(receipt) if full else json.loads(summary.read_bytes())
    time0=datetime.fromisoformat((ARCHIVE/bundle/"result.txt").read_text(encoding="utf-8-sig").split()[0])
    time1=datetime.strptime(receipt.split("_",1)[1],"%Y%m%d_%H%M%S_%f").astimezone()
    need(time1>time0 and v["session"]==receipt and not v["error"] and not v["metric"] and
         v["source"]==sha(folder/"timing.json"),"invalid receipt")
    if kind=="row_diagnostic":
        j=v["joined"]
        need(v["run"]==grid and v["validated"]>=301 and j and j["confirmed"] and
             j["checked"]>=15 and v["epoch"]==cfg.epoch,"C1 required")
    else:
        need(v["pass_region"] and v["image"]==s and v["frames"]>=301 and v["region"]["matched"]==v["frames"],
             "D1 required for all frames")
    need(m["grid"]==r["grid"] and r["epoch"]==cfg.epoch,"mismatched epoch")
    return dict(mode="row_diagnostic",run=grid,metric=False,image=s,image_mode=kind,sha=r["sha"],
                epoch=cfg.epoch,grid=m["grid"],bundle=bundle,program=logs,session=receipt,proof=sha(summary))

def activate(bundle,receipt):
    rec=build(bundle,receipt,True)
    need(ACTIVE.resolve()==ACTIVE,"active profile path")
    if ACTIVE.exists():current()
    temp=ACTIVE.with_name(f"grid_{time.time_ns()}.json")
    with temp.open("x",encoding="utf8") as f:f.write(dump(rec)+"\n")
    os.replace(temp,ACTIVE)
    return current()

def current():
    need(ACTIVE.resolve()==ACTIVE and ACTIVE.is_file(),"missing active profile")
    r=json.loads(ACTIVE.read_bytes())
    need(r==build(r["bundle"],r["session"]),"invalid profile")
    return r

def show_grid(r):
    s=r["post"]
    a=r["photometry"]
    j=r["joined"]
    print("完整帧 %d    缺帧 %s    整段接收 %.2f FPS"%(r["validated"],r["stream"].get("absent_ids","?"),s["wall_receive_fps"]))
    if s["shown"]:print("显示 %.2f FPS    清屏 %d 次"%(s["wall_submit_fps"],s["clears"]))
    if a["n"]:
        print("左右灰度 %.1f / %.1f    可信 %.1f%%    着色 %.1f%%"%(
              a["left"]["mean"],a["right"]["mean"],a["reliable"],a["overlay"]))
        print("抽查中连通域错误 %d / %d"%(a["cc_errors"],a["n"]))
    if j:print("串口与网口对照 %d    %s"%(j["checked"],"通过" if j["confirmed"] else "未通过"))
    print("整链门禁", "通过" if r["qualified"] else "未通过",", ".join(r["issues"]))
    print("本机记录",r["session"])
    return not r["error"] and r["qualified"] and (not j or j["confirmed"])

def main(a):
    p=activate(*a.activate) if a.activate else current()
    print("已核验接收配置   %s    网格 %d"%(p["image_mode"],p["epoch"]),flush=True)
    if a.activate or a.check:
        print("配置来源",p["image"],p["session"])
        return 0
    print("仅实况，无毫米标定。掉电后必须恢复对应 SRAM 固件。",flush=True)
    if a.health:
        need(12<=a.seconds<=300,"12..300 seconds")
        if p["image_mode"]=="component_diagnostic":
            result=regions.run(p["image"],a.seconds)
            regions.show(result)
            ok=result["transport"] and result["pass_region"]
        else:
            regions.port_check()
            ok=show_grid(read_grid(p["run"],a.seconds,False,True,False))
    else:
        need(0<=a.seconds<=3600,"bad duration")
        print("按 1 到 5 切换视图，G 调预览亮度，R 切换原图和校正，Esc 退出。",flush=True)
        ok=show_grid(read_grid(p["run"],a.seconds,True,False,False))
    return 0 if ok else 2

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    g=ap.add_mutually_exclusive_group()
    g.add_argument("--activate",nargs=2)
    g.add_argument("--health",action="store_true")
    g.add_argument("--check",action="store_true")
    ap.add_argument("--seconds",type=int,default=0)
    try:raise SystemExit(main(ap.parse_args()))
    except (ValueError,RuntimeError,OSError) as e:
        print("未能核验当前实况。请检查板卡供电、网线和临时固件，退出其他接收程序。",flush=True)
        print("详细原因",e,flush=True)
        raise SystemExit(1)
