"""Interactive VGA calibration. Records corner coordinates only. No image files."""
from live_portal_v10 import (Portal,validate,ACTIVE,STALE,paused,cv2,np,sys,ROOT,threading,
                             time,need,json,datetime,identity)
from pathlib import Path
import hashlib,math,tkinter as tk,os
import site
sys.path.append(site.getusersitepackages())
from PIL import Image,ImageTk
from collections import deque
OUT=ROOT/"board_test_kit/results_v10"
GRID=(9,6)
GUIDES=["居中正对，两眼都看全棋盘","往左移一点，保持完整","往右移一点，保持完整","往上移，稍微倾斜","往下移，稍微倾斜",
        "左边向镜头转约 25°","右边向镜头转约 25°","上边向镜头转约 25°","下边向镜头转约 25°","往后退一点，保持清晰",
        "靠近一些，棋盘占画面约六成","左上角，略微转动","右上角，略微转动","左下角，略微转动","右下角，略微转动",
        "居中，顺时针转约 20°","居中，逆时针转约 20°","向左移动并抬高左边","向右移动并抬高右边","拉远后再向右倾",
        "近一点，左边靠近镜头","近一点，右边靠近镜头","上沿靠近镜头，保持静止","下沿靠近镜头，保持静止","移回中央，略微斜放"]
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,data):
    with p.open("x",encoding="utf8") as f:json.dump(data,f,allow_nan=False,ensure_ascii=False,separators=(",",":"))
def target(a):
    found,v=cv2.findChessboardCornersSB(a,GRID,flags=cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_ACCURACY)
    if not found:return None
    q=v.reshape(6,9,2).astype(float)
    if q[0,-1,0]<q[0,0,0]:q=q[::-1,::-1].copy()
    if q[-1,0,1]<=q[0,0,1]:return None
    return q.reshape(54,2)
def compare(q):
    p=q.reshape(2,6,9,2)
    a,b=p[:,:,-1]-p[:,:,0],p[:,-1]-p[:,0]
    if np.min(a[:,:,0])<64 or np.min(b[:,:,1])<35:return '请靠近一点，保持横屏'
    if np.any(q.min(axis=(0,1))<6) or np.any(q.max(axis=(0,1))>[633,473]):return '边缘太近，请稍微后退'
    delta=q[0]-q[1]
    if abs(np.median(delta[:,1]))>18 or np.max(abs(delta[:,1]))>32 or not (3<np.median(delta[:,0])<150):return '请保持横屏，两眼棋盘方向一致'
    if np.min(np.linalg.norm(np.diff(p,axis=2),axis=-1))<6:return '格子太小，请稍微靠近'
    return ''
def signature(q):
    p=q[0].reshape(6,9,2)
    left,right=p[-1,0]-p[0,0],p[-1,-1]-p[0,-1]
    up,lower=p[0,-1]-p[0,0],p[-1,-1]-p[-1,0]
    l=lambda a:np.linalg.norm(a)
    return np.r_[q[0].mean(0)/45.,math.log((l(up)+l(lower))/2)/.115,
            np.arctan2(up[1],up[0])/.175,np.log(l(left)/l(right))/.075,np.log(l(up)/l(lower))/.055]
def far(q,history):
    s=signature(q)
    return not history or min(np.linalg.norm(s-p) for p in history)>1.
def record(f):
    c=f["certificate"]
    return dict(frame=int(f["frame_id"]),tick=str(c["tick"]),crc="%08X"%f['crc32'],
        skew=float(c['skew_lines']),epoch=int(f['cfg_epoch']),stamp=datetime.now().isoformat(timespec="milliseconds"))
class Collector(Portal):
    def __init__(self,d):
        super().__init__()
        self.out=d
        self.exit=threading.Event()
        self.preview=None
        self.count=0
        self.proposals=[]
        self.message="正在接收同帧的两幅 VGA 原图"
        self.last_ok=0.
        self.quality=""
    def frames(self,rx,p,token):
        ix=0
        history=deque(maxlen=3)
        last=None
        last_time=0.
        start=time.monotonic()
        while not self.exit.is_set() and time.monotonic()-start<1200:
            if ACTIVE.read_bytes()!=token:raise ValueError("profile changed")
            if (self.out/"finish").exists():break
            rx.drain()
            _,batch,_,_=rx.read(time.perf_counter())
            if not batch or identity(batch[-1])==last:
                self.exit.wait(.012)
                if time.monotonic()-last_time>1.3:self.preview=None
                continue
            f=batch[-1]
            last=identity(f)
            need((f["width"],f["height"],f["calib_id"],f["cfg_epoch"],f["frac"],f["flags"])==
                 (640,480,0,p["epoch"],6,13),"unverified mode")
            t=time.monotonic()
            last_time=t
            eyes=[np.ascontiguousarray(f[k]) for k in ('raw_left','raw_right')]
            tag=record(f)
            if abs(tag['skew'])>1. or f["certificate"]["loc_error"]:continue
            pts=[target(im) for im in eyes]
            count=sum(q is not None for q in pts)
            channel=[]
            for im,q in zip(eyes,pts):
                out=cv2.cvtColor(im,cv2.COLOR_GRAY2RGB)
                if q is not None:
                    for u,v in np.rint(q).astype(int):cv2.circle(out,(u,v),3,(26,245,159),-1,cv2.LINE_AA)
                channel.append(out)
            self.preview=cv2.resize(np.hstack(channel),(1088,408),interpolation=cv2.INTER_AREA)
            self.quality="左目  %s      右目  %s       #%s      同步 %.3f 行"%(
                54 if pts[0] is not None else '未找到',54 if pts[1] is not None else '未找到',tag["frame"],tag["skew"])
            if count<2:
                history.clear()
                self.message="两眼都要看到全部 10×7 格，避开反光，不要挡住边角"
            else:
                q=np.stack(pts)
                reason=compare(q)
                if reason or not far(q,self.proposals):
                    history.clear()
                    self.message=reason or "这个姿态已有，换一个位置或倾角"
                elif t-self.last_ok<1.05:
                    self.message="已记录，请变换姿态"
                    history.clear()
                else:
                    if history and t-history[-1][0]>.8:history.clear()
                    history.append((t,q,tag))
                    self.message="已找到双目角点，稳住片刻  %d / 3"%len(history)
                    if len(history)==3:
                        values=np.stack([item[1] for item in history])
                        drift=float(np.percentile(np.linalg.norm(values-values[1],axis=-1),95))
                        if drift<=3.5:
                            # Save one real pair, never the average of moving boards.
                            xyz=values[1]
                            index=len(self.proposals)+1
                            receipt=dict(index=index,split="check" if index%5==0 else "fit",
                                L=xyz[0].tolist(),R=xyz[1].tolist(),drift_px=drift,
                                **history[1][2])
                            write(self.out/("pose_%03d.json"%index),receipt)
                            self.proposals.append(signature(xyz))
                            self.count=index
                            history.clear()
                            self.last_ok=t
                            print("POSE",index,receipt['frame'],receipt['split'],round(drift,2),np.round(xyz[0].mean(0)).tolist(),flush=True)
                        else:self.message="已识别，保持静止半秒"
            if ix%45==0:print("LIVE",tag["frame"],count,self.count,[round(float(im.mean())) for im in eyes],self.message,flush=True)
            ix+=1
            if self.count>=32:break
            self.exit.wait(.025)
    def work(self):
        try:
            self.touch=time.perf_counter()
            self.session()
        except Exception as e:
            print("ERROR",type(e).__name__,e,flush=True)
        finally:
            self.preview=None
            self.exit.set()
def ui(d):
    top=tk.Tk()
    top.title('OmniStereo   |   VGA   |   iPad 双目标定')
    top.configure(bg='#0b1421')
    top.resizable(False,False)
    def label(size,col):
        a=tk.Label(top,bg='#0b1421',fg=col,font=('Microsoft YaHei UI',size,'bold'),justify='left',anchor='w')
        a.pack(fill='x',padx=16,pady=3)
        return a
    title=label(14,'#51e7bf')
    guide=label(19,'#f5f8ff')
    view=tk.Label(top,bg='#101e32',width=1088,height=408,bd=0)
    blank=ImageTk.PhotoImage(Image.new("RGB",(1088,408),(18,29,46)))
    view.configure(image=blank)
    view.pack(padx=15,pady=5)
    status=label(13,'#ffc262')
    quality=label(11,'#96b5d4')
    label(10,'#819ab6').configure(text='横屏锁定方向和缩放   ·   自动收集不同姿态   ·   仅存角点和参数   ·   Esc 停止')
    x=Collector(d)
    def stop(*_):x.exit.set()
    top.protocol("WM_DELETE_WINDOW",stop)
    top.bind("<Escape>",stop)
    end=[0]
    def show():
        if x.exit.is_set():
            view.configure(image=blank);view.pic=None
            title.configure(text='已结束    %d 个姿态    未保存照片'%x.count)
            guide.configure(text='正在核验角点' if x.count>=20 else '标定已停止')
            quality.configure(text='');status.configure(text='')
            top.after(1200,top.destroy)
            return
        n=x.count
        title.configure(text="OmniStereo   /   实机标定     640 × 480    ·    %d / 25  组"%(n))
        guide.configure(text=("第 %02d 组   "%(n+1)+GUIDES[n]) if n<len(GUIDES) else "已满 25 组，可继续补充边角姿态或按 Esc 完成")
        status.configure(text=x.message)
        quality.configure(text=x.quality)
        v=x.preview
        if v is not None:
            rgb=ImageTk.PhotoImage(Image.fromarray(v))
            view.configure(image=rgb);view.pic=rgb
        else:
            view.configure(image=blank);view.pic=None
        top.after(55,show)
    top.attributes("-topmost",True)
    top.after(1750,lambda:top.attributes("-topmost",False))
    top.update_idletasks()
    top.geometry('+10+10')
    worker=threading.Thread(target=x.work,daemon=True)
    worker.start()
    top.after(20,show)
    try:top.mainloop()
    finally:
        stop()
        worker.join(5)
        print("EXIT",x.count,flush=True)
if __name__=="__main__":
    cv2.setNumThreads(1)
    need(sys.argv[1:]==["--live-corners-only"] and not paused(),"explicit mode required")
    d=OUT/("ipad_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    d.mkdir()
    print(d.name,flush=True)
    p,_=validate()
    write(d/"manifest.json",dict(profile=p,source="VGA_RAW",grid=GRID,version=digest(Path(__file__)),
        split="Every fifth accepted pose is held out, in acquisition order",image_files=False))
    ui(d)
