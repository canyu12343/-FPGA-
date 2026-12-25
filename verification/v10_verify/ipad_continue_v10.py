"""Continue only an explicitly opened, unsealed, corner-only VGA session."""
from ipad_resume_v10 import (OUT,Path,ROOT,need,digest,validate,paused,datetime,ui,cv2,write)
from ipad_fit_v10 import read,describe
import re,sys,json,os,ctypes

def state(key):
    d,fit,hold,hashes=read(key)
    need(not (d/"fit.json").exists() and not (d/"calib_640x480.json").exists(),"already frozen")
    need(not paused(),"another board test is active")
    m=json.loads((d/"manifest.json").read_bytes())
    active,rx=validate()
    need(all(m["profile"][k]==active[k] for k in
         ("image","run","image_mode","sha","mode","epoch","grid","metric")),"original diagnostic image required")
    need(len(fit)+len(hold)<32,"complete")
    need(all(p.stem in ("finish","manifest") or p.name.startswith(("resume_","pose_","continue_","progress_")) for p in d.iterdir()),"unexpected item in calibration folder")
    marker=d/"finish"
    if marker.exists():
        need(marker.resolve()==marker and marker.read_bytes()==b"replace-ui","other session")
    print("同机位 VGA 原图，已保留",len(fit)+len(hold),"组，拟合",len(fit),"组，独立核验",len(hold),"组。")
    print("当前覆盖",round(describe(fit).get('coverage',0.)*100.,1),"%")
    return d,hashes
def run(args):
    need(len(args) in (1,2) and args[0] in ("--check","--continue"),"explicit mode")
    cv2.setNumThreads(1)
    if len(args)==2:key=args[1]
    else:
        sessions=[p.name for p in OUT.glob("ipad_*") if re.fullmatch(r"ipad_\d{8}_\d{6}_\d{6}",p.name)
             and (p/"manifest.json").is_file() and not (p/"fit.json").exists()]
        need(len(sessions)==1,"需要指定未完成的角点目录")
        key=sessions[0]
    d,hashes=state(key)
    if args[0]=="--check":return
    # A process-local Windows session lock prevents double clicks from opening two cameras.
    lib=ctypes.WinDLL("kernel32",use_last_error=True)
    lib.CreateMutexW.argtypes=(ctypes.c_void_p,ctypes.c_int,ctypes.c_wchar_p)
    lib.CreateMutexW.restype=ctypes.c_void_p
    lib.CloseHandle.argtypes=(ctypes.c_void_p,)
    h=lib.CreateMutexW(None,False,"Local\\OmniStereoV10Calibration")
    need(h and ctypes.get_last_error()!=183,"已经打开标定窗口")
    try:
        from tkinter import messagebox
        consent=messagebox.askokcancel("继续标定 · 仅保存角点",
           "请保持同一双目装置，iPad 棋盘缩放比例与方向不变。\n"
           "关闭实况网页和其他接收程序，记下 10 格的总宽。\n\n"
           "如果装置或缩放已变，请取消并重新采集。确认后从现有角点继续。")
        if not consent:return
        need(state(key)[1]==hashes,"capture changed")
        marker=d/"finish"
        if marker.exists():marker.unlink()
        write(d/("continue_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json"),
                dict(controller=digest(Path(__file__)),ui=digest(Path(__file__).with_name("ipad_resume_v10.py")),
                     time=datetime.now().isoformat(),input_hashes=hashes))
        ui(d)
    finally:lib.CloseHandle(h)
if __name__=="__main__":
    try:run(sys.argv[1:])
    except (ValueError,RuntimeError,OSError) as exc:
        print("无法接续标定。",exc)
        raise SystemExit(1)

