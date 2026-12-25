"""Portable field session for this specific PG200 + OV5640 pair.

This entry never changes a network adapter. The only programming path
requires the explicit 'load' action and the original released SRAM image.
"""
from pathlib import Path
import hashlib,io,json,sys,subprocess,re,time,os,tempfile,zipfile
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
KIT=ROOT/"verification/teammate_field_kit"
sys.path.insert(0,str(KIT))
def require(ok,label):
    if not ok:raise ValueError(label)
def sha(b):return hashlib.sha256(b).hexdigest()
def local(p):
    require(p.resolve()==p and p.is_file(),"文件不存在或重定向 "+p.name)
    return p.read_bytes()
def manifest():
    cfg=json.loads(local(HERE/"binding.json"))
    for name,digest in cfg["files"].items():
        p=ROOT/name
        require(p.resolve().is_relative_to(ROOT) and sha(local(p).replace(b"\r\n",b"\n"))==digest,"仓库文件变化 "+name)
    m=json.loads(local(HERE/"calib_640x480.json"))
    require(m["size"]==[640,480] and m["valid"] is True and m["source_mode"]=="pg200_osc9_raw_corners"
        and m["fit_sha256"]==cfg["fit_sha256"] and 27.5<=m["baseline_mm"]<=33.
        and m["p95_vertical_px"]<=.50 and m["rms"]<=.35 and
        cfg["protocol"]=="OSV8" and cfg["images"]==0,"标定证据不匹配")
    return cfg,m
def bitstream(cfg):
    """Recover one checked image from the V9 release already tracked in Git."""
    report=json.loads(local(ROOT/"verification/board_test_kit/results_v9/native_io/board.json"))
    rel=report["bit"]
    require(report["bench_eligible"] and report["all_seeds_passed"] and
        rel==".sim_out/v9/"+report["selected"]+"/prj_tasks/pnr_1/generate_bitstream/io_v9.sbit" and
        re.fullmatch(r"[0-9a-f]{64}",cfg["sram_sha256"]) and
        cfg["sram_sha256"]==report["sha256"],"位流发布证据不匹配")
    # Always verify the original release before using any cached bytes.
    release=local(KIT/"teammate_field_kit.zip")
    require(sha(release)==cfg["parent_package"],"仓库内的原版位流资源有变化，请检查 Git 文件")
    cache=ROOT/".sim_out/v10/rig_cache"/cfg["sram_sha256"]
    require(cache.resolve()==cache,"缓存路径被重定向")
    cache.mkdir(parents=True,exist_ok=True)
    target=cache/"io_v9.sbit"
    with tempfile.TemporaryDirectory(prefix="verify_",dir=cache.parent) as temp:
        d=Path(temp).resolve()
        with zipfile.ZipFile(io.BytesIO(release)) as z:
            names=z.namelist()
            require(len(set(names))==len(names) and rel in names and all(
                (d/n).resolve().is_relative_to(d) and ".." not in Path(n).parts
                for n in names),"发布存档路径异常")
            z.extractall(d)
        r=subprocess.run([sys.executable,"-B","-X","utf8","docs/v9_verify/report_io.py","--check"],
            cwd=d,capture_output=True,timeout=120)
        require(r.returncode==0 and r.stdout.decode("utf8").strip()==cfg["sram_sha256"],
            "原始发布校验未通过 "+r.stderr.decode("utf8","replace")[-200:])
        blob=local(d/rel)
        require(sha(blob)==cfg["sram_sha256"],"原始 SRAM 位流校验失败")
        if not target.exists():
            with target.open("xb") as out:out.write(blob)
    require(sha(local(target))==cfg["sram_sha256"],"本地缓存不匹配，请用干净的 Git 副本重试")
    return target
def programmer():
    key="cdt_cfg_shell.exe"
    custom=os.environ.get("PG200_CFG")
    if custom:
        x=Path(custom.strip('"'))
        require(x.is_absolute() and x.name.lower()==key and x.is_file(),"PG200_CFG 需要指向 cdt_cfg_shell.exe")
        return x.resolve()
    for root in ("D:/","C:/","E:/"):
        p=Path(root)/"PDS_2025.2/PDS_2025.2-ads/bin"/key
        if p.is_file():return p.resolve()
    return None
def assess(log,loading):
    require("cfg_scan_chain successfully" in log and not re.search(r"(?m)^\s*E:",log)
        and len(re.findall(r"(?m)^Cable index ",log))==1 and
        len(re.findall(r"(?m)^PG2L200H\s*$",log))==1 and
        len(re.findall(r"This device configure situation",log))==1,
        "JTAG 请只连接一块 PG2L200H 及下载器，再查看日志")
    if loading:require("cfg_program successfully" in log and "The done bit is 1" in log,"下载未确认")
def program(cfg):
    path=bitstream(cfg)
    exe=programmer()
    require(exe is not None,"找不到 PDS 2025.2。将 PG200_CFG 指向 cdt_cfg_shell.exe，或使用 PDS 图形界面打开 01 显示的 .sbit。")
    require(re.fullmatch(r"[A-Za-z]:/[A-Za-z0-9 _./()-]+",path.as_posix()),"请将仓库克隆到英文路径，例如 D:/PG200_field")
    print("本操作使用 OSV8 广播。请用网线直连开发板与电脑，不得经路由器。")
    if input("确认单板直连并只写入 SRAM，请输入 LOAD 再回车，其他输入取消。 ").strip()!="LOAD":
        print("已取消，无下载动作。")
        return
    d=KIT/"handoff_logs"/str(time.time_ns())
    require(d.resolve()==d,"日志路径")
    d.mkdir(parents=True,exist_ok=False)
    def invoke(name,lines):
        p=d/(name+".tcl")
        with p.open("x",encoding="ascii") as f:f.write("\n".join(lines+["exit"])+"\n")
        r=subprocess.run([str(exe),"-ip","127.0.0.1","-port","65510","-file",p.as_posix()],cwd=d,
            stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=180,
            creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
        with (d/(name+".log")).open("xb") as f:f.write(r.stdout)
        require(r.returncode==0,"下载程序异常，见 "+str(d))
        assess(r.stdout.decode("ascii","replace"),name=="load")
    invoke("scan",["cfg_scan_chain"])
    require(sha(local(path))==cfg["sram_sha256"],"位流发生变化")
    invoke("load",["cfg_scan_chain","cfg_assign_file -file {"+path.as_posix()+"}","cfg_program"])
    print("SRAM 已确认 DONE=1。没有写 Flash，断电后需重新加载。")
def main(mode):
    cfg,ref=manifest()
    if mode=="load":return program(cfg)
    import cv2,numpy as np
    cv2.setNumThreads(1)
    if mode=="check":
        require(hasattr(cv2,"SIFT_create") and hasattr(cv2,"findChessboardCornersSB"),"请安装 opencv-python 4.5 或更高版本")
        print("校验通过，Python",sys.version.split()[0],"OpenCV",cv2.__version__,"NumPy",np.__version__)
        print("640×480，原图双目，左 CAM1、右 CAM2。OSV8 UDP 52008。")
        print("原版位流",bitstream(cfg))
        print("下载器工具",programmer() or "未找到，请设置 PG200_CFG 或使用 PDS GUI")
        print("已读取仓库中的标定，基线 %.3f mm，焦距 %.2f px，留验 P95 %.3f px。" %
              (ref['baseline_mm'],ref['fx'],ref['p95_vertical_px']))
        print("本项仅验证文件，不代表板上固件或网卡已就绪。")
        return
    if mode=="preview":
        from rig_view import preview
        results=preview(ref)
        if results:
            p=KIT/"handoff_logs"/("alignment_"+str(time.time_ns())+".json")
            require(p.resolve()==p,"日志路径")
            p.parent.mkdir(exist_ok=True)
            with p.open("x",encoding="utf8") as fp:json.dump(dict(fit=cfg["fit_sha256"],results=results,images=0),fp,indent=2,allow_nan=False)
        return
    if mode=="capture":
        print("确认纸盒在两个画面都完整，保持原装置、镜头、眼序和 VGA 模式。")
        entry=KIT/"teammate_box_capture.py"
        r=subprocess.run([sys.executable,"-B","-X","utf8","-u",str(entry),"--mode","osv8"],cwd=ROOT)
        raise SystemExit(r.returncode)
    if mode=="audit":
        from rig_audit import audit
        audit(ROOT,cfg)
        return
    raise ValueError("只接受 check / load / preview / capture / audit")
if __name__=="__main__":
    try:
        if len(sys.argv)!=2:raise ValueError("请从对应的编号入口启动")
        main(sys.argv[1])
    except (ValueError,KeyError,ImportError,TypeError,RuntimeError,OSError,zipfile.BadZipFile,subprocess.TimeoutExpired) as exc:
        print("未完成。",exc)
        sys.exit(1)
