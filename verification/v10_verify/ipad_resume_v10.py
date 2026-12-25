"""Resume a previously interrupted corner session, preserving all accepted poses."""
from ipad_corners_v10 import *
import re
class Resume(Collector):
    def __init__(self,d):
        super().__init__(d)
        for i,p in enumerate(sorted(d.glob("pose_*.json")),1):
            pose=json.loads(p.read_bytes())
            need(pose["index"]==i and p.name=="pose_%03d.json"%i,"missing pose")
            self.proposals.append(signature(np.array([pose["L"],pose["R"]])))
        self.count=len(self.proposals)
        print("RESUME",self.count,flush=True)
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
    x=Resume(d)
    def stop(*_):x.exit.set()
    top.protocol("WM_DELETE_WINDOW",stop)
    top.bind("<Escape>",stop)
    preview=ImageTk.PhotoImage(Image.new('RGB',(1088,408)))
    last=[None]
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
            try:
                if last[0] is not v:
                    preview.paste(Image.fromarray(v))
                    view.configure(image=preview)
                    last[0]=v
            except (tk.TclError,MemoryError):
                last[0]=None
        else:
            view.configure(image=blank);view.pic=None;last[0]=None
        top.after(90,show)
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
    need(len(sys.argv)==3 and sys.argv[1]=="--resume" and re.fullmatch(r"ipad_\d{8}_\d{6}_\d{6}",sys.argv[2]),"explicit session")
    d=OUT/sys.argv[2]
    m=json.loads((d/"manifest.json").read_bytes())
    need(d.resolve()==d and m["profile"]==validate()[0] and m["version"]==digest(Path(__file__).with_name("ipad_corners_v10.py"))
         and not (d/"fit.json").exists() and not paused(),"profile changed")
    flag=d/"finish"
    if flag.exists():
        need(flag.resolve()==flag and flag.read_bytes()==b"replace-ui","unrelated marker")
        flag.unlink()
    write(d/("resume_"+datetime.now().strftime("%H%M%S_%f")+".json"),dict(code=digest(Path(__file__)),backend=m["version"]))
    ui(d)
