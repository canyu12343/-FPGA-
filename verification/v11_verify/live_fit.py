"""Real-camera parcel inspection on the same localhost stream as live_eyes.

A presented result owns both its pixels and its wire identity. Rejection,
loss, age or a change of view never substitutes the previous dimensions.
"""
import tkinter as tk
import threading
from PIL import Image,ImageTk
from facet_survey import snap,current,HTTPConnection,edge,m,time,np,cv2
from geometry_v11 import facet_view as view,upright
from collections import deque

CAUSE={
    "no_wall_candidate":"本帧没有确认竖直面",
    "sparse_lid":"请让两个镜头看到更多顶面",
    "inconsistent_lid":"顶面深度有冲突",
    "localized_lid":"顶面支持点分布太集中",
    "dispersed_roof":"顶面高度分散",
    "no_upright_face":"未找到与桌面垂直的主面",
    "unconfirmed_edge":"双眼没有确认同一条边",
    "unverified_rear":"顶面后沿缺少视差支持",
    "flat_or_unverified":"无法把实物和桌面印刷区分开",
    "weak_edges":"可见轮廓太短",
    "ambiguous_rear":"顶部有多个可能的后沿",
    "unsupported_contact":"未找到可靠接触线",
    "dim":"请检查照明或镜头遮挡",
    "no_live_frame":"等待工作站的完整帧",
    "depth_conflict":"视差与拟合框冲突",
    "too_little_table":"画面需要更多可见桌面"
}


def solve_once(meta,d):
    if meta["dim"]:return dict(reason="dim")
    if not meta["loc_ok"] or meta["loc_error"]:return dict(reason="locator_fault")
    try:return upright.run(d,meta["cam"],"depth","lid")
    except m.NUMERIC as exc:return dict(reason=str(exc)[:70])


def work(slot,stop):
    c=HTTPConnection("127.0.0.1",18613,timeout=2)
    _,geom,_=current()
    prev="";trace=0.
    times=deque(maxlen=24)
    try:
        while not stop.is_set():
            try:meta,data=snap(c,geom,prev)
            except TimeoutError:
                slot[0]=None
                times.clear()
                continue
            prev=meta["key"]
            t=time.monotonic()
            z=solve_once(meta,data)
            ms=(time.monotonic()-t)*1000.
            age=meta["age_ms"]+ms
            if not 0<=age<1500:
                slot[0]=None
                continue
            times.append(time.monotonic())
            rate=(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0.
            slot[0]=(t,meta,data,z,ms,rate)
            if t-trace>10:
                print("solve",meta["frame"]["id"],"estimate" if z.get("box") else z.get("reason"),
                      round(ms,1),flush=True)
                trace=t
            stop.wait(max(.004,.086-ms*.001))
    finally:c.close()


def build():
    cv2.setNumThreads(1)
    root=tk.Tk()
    root.title("OmniStereo  |  纸盒测量与三维点云    ·    同帧实测")
    sw,sh=root.winfo_screenwidth(),root.winfo_screenheight()
    w=int(min(640,sw*.46,(sh-242)*2/3))//4*4
    h=w*3//4
    width=w*2+16; height=h+180
    bg="#0c1721";light="#e7eef1";muted="#a3bac9";green="#52e8c9";amber="#ffce74"
    panel=tk.Canvas(root,width=width,height=height,highlightthickness=0,bg=bg)
    panel.pack()
    root.resizable(False,False)
    root.geometry("+%d+%d"%(max(0,(sw-width)//2),max(0,(sh-height-55)//2)))
    def label(x,y,txt="",size=11,color=light,bold=False,align="w"):
        return panel.create_text(x,y,anchor=align,text=txt,fill=color,
            font=("Microsoft YaHei UI",size,"bold" if bold else "normal"))
    def update(item,txt,color=None):
        panel.itemconfigure(item,text=txt,**({"fill":color} if color else {}))
    label(14,24,"OmniStereo    /    纸盒测量",14,light,True)
    source=label(width-14,24,"连接实时工作站",11,muted,align="e")
    titles=[label(i+14,61,"",11,green,True) for i in (0,w+16)]
    slots=[panel.create_image(i,80,anchor="nw") for i in (0,w+16)]
    panel.create_line(14,43,width-14,43,fill="#324552")
    result=label(14,h+106,"等待双目图像",14,light,True)
    detail=label(14,h+138,"",10,muted)
    keys="拖动旋转   滚轮缩放   双击复位   R 左右目   G 框线   Esc 关闭"
    label(14,h+164,keys,10,muted)
    label(width-14,h+164,"青色实线为拟合边    黄色虚线为遮挡边",10,amber,align="e")
    held=[]; slot=[None]; stop=threading.Event()
    who=0; line=True; anchor=None; turn=-.48; pitch=.24; zoom=1.; last=None; log=0.
    def start(e):
        nonlocal anchor
        if e.x>w:anchor=e.x,e.y,turn,pitch
    def drag(e):
        nonlocal turn,pitch
        if anchor is not None:
            x,y,a,b=anchor
            turn=a+(e.x-x)*.009; pitch=min(1.3,max(-1.3,b+(y-e.y)*.009))
    def release(e):
        nonlocal anchor
        anchor=None
    def wheel(e):
        nonlocal zoom
        if e.x>w:zoom=max(.4,min(4.,zoom*1.12**np.sign(e.delta)))
    def home(e):
        nonlocal turn,pitch,zoom,anchor
        turn,pitch,zoom,anchor=-.48,.24,1.,None
    def change(e):
        nonlocal who,line
        if e.keysym.lower()=="r":who=1-who
        else:line=not line
    def clear():
        nonlocal last
        last=None
        held.clear()
        for i in slots:panel.itemconfigure(i,image="")
        update(source,"等待实时工作站")
        for title in titles:update(title,"")
        update(result,"等待新的完整帧，尺寸已清空",amber)
        update(detail,"本窗口不读取录像，不显示历史测量")
    def tick():
        nonlocal last,log
        row=slot[0]
        now=time.monotonic()
        if not row or now-row[0]+row[1]["age_ms"]*.001>1.6:
            if last is not None:clear()
        elif last!=(row[0],who,turn,pitch,line,zoom):
            t,meta,data,z,ms,rate=row
            last=(t,who,turn,pitch,line,zoom)
            cam=meta["cam"];box=z.get("box")
            # The image, projected model and cloud share one immutable payload.
            a=view.registered(data,cam,box if line else None,who)
            b,num=view.cloud(data,cam,box,turn,pitch,zoom)
            for i,pix in enumerate((a,b)):
                img=Image.fromarray(pix)
                if w!=640:img=img.resize((w,h),Image.Resampling.BILINEAR)
                if i>=len(held):
                    held.append(ImageTk.PhotoImage(img))
                    panel.itemconfigure(slots[i],image=held[i])
                else:held[i].paste(img)
            update(source,f"#{meta['frame']['id']}     接收 {meta['fps']:.1f} FPS    求解 {rate:.1f} 次/秒    {ms:.0f} ms")
            update(titles[0],("左目" if who==0 else "右目")+"校正图    /    "+("框线已隐藏" if not line else "立体投影" if box else "未拟合"))
            update(titles[1],f"FPGA 视差点云    /    {'目标附近' if box else '全视野'} {num:,} 个有效点")
            if box:
                dims=" × ".join(f"{v:.1f}" for v in box["dims"])
                center=",  ".join(f"{v:.1f}" for v in box["xyz"])
                proof=z["depth_proof"]
                update(result,f"实验估计    {dims} mm        {box['volume_cm3']:.1f} cm³        中心距 {box['rig_range_mm']:.1f} mm",green)
                update(detail,f"左目坐标  ({center}) mm     视差一致 {proof['agree']:,} / {proof['trusted']:,}     后沿灵敏度 {z['checks']['lid_fit']['mm_per_image_pixel']:.1f} mm/px")
            else:
                reason=z.get("reason","")
                update(result,"本帧不报尺寸    "+CAUSE.get(reason,"可见面或深度支持不足"),amber)
                update(detail,"两眼要能同时看见桌面、盒子正面和顶面     "+reason[:72])
            if now-log>10:
                print("display",meta["frame"]["id"],"box" if box else "none",num,flush=True)
                log=now
        root.after(40,tick)
    panel.bind("<Button-1>",start);panel.bind("<B1-Motion>",drag)
    panel.bind("<ButtonRelease-1>",release)
    root.bind("<MouseWheel>",wheel)
    panel.bind("<Double-Button-1>",home)
    root.bind("<Escape>",lambda e:root.destroy())
    root.bind("<r>",change);root.bind("<g>",change)
    root.attributes("-topmost",True)
    root.after(3000,lambda:root.attributes("-topmost",False))
    root.lift();root.focus_force()
    threading.Thread(target=work,args=(slot,stop),daemon=True).start()
    tick()
    try:root.mainloop()
    finally:stop.set()


if __name__=="__main__":
    build()
