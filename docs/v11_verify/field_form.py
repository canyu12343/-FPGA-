"""Local confirmation and tape entry. Only a physical operator can trigger a shot."""
from field_intake import (RESULTS,Path,BOXES,SURFACE,LIGHT,BANDS,GOAL,label,totals,collect)
from field_sequence import next_view,progress,DEVELOPMENT
from tkinter import ttk,messagebox
import tkinter as tk
import threading,queue,sys,re
import json


def main(session):
    if not re.fullmatch(r"hallway_\d{8}_\d{6}",session):raise SystemExit("session")
    base=RESULTS/session
    private=Path(RESULTS.anchor)/"OmniStereo_Private"/session
    if base.resolve()!=base or private.resolve()!=private:raise SystemExit("location")
    base.mkdir(exist_ok=True)
    file=base/"operator_presets.json"
    catalog=json.loads(file.read_bytes()) if file.resolve()==file and file.is_file() else {}
    examples=catalog.get("boxes_cm",{})
    names={"S":"小纸箱","M":"中纸箱","L":"大纸箱","X":"手机白盒","Y":"其他盒一","Z":"其他盒二"}
    by_name={v:k for k,v in names.items()}
    presets=catalog.get("appearance",{})
    places={"半米俯拍":"C","原常规":"N","远距":"F","新位置一":"A","新位置二":"B","新位置三":"D"}
    start=catalog.get("position","半米俯拍")
    first_band=catalog.get("band","0.5 m")
    root=tk.Tk()
    root.title("OmniStereo  |  #1  实物补拍 · 按盒子名称选择")
    root.configure(bg="#0e1823")
    root.option_add("*Font",("Microsoft YaHei UI",10))
    root.option_add("*TCombobox*Listbox.font",("Microsoft YaHei UI",10))
    pad=tk.Frame(root,bg="#0e1823")
    pad.pack(padx=14,pady=9)
    def text(s,fg="#dce7ef",size=10,bold=False):
        v=tk.Label(pad,text=s,bg="#0e1823",fg=fg,anchor="w",font=("Microsoft YaHei UI",size,"bold" if bold else "normal"),justify="left")
        v.pack(fill="x",pady=2)
        return v
    def row():
        v=tk.Frame(pad,bg="#0e1823")
        v.pack(fill="x",pady=4)
        return v
    controls=[]
    def field(container,title,value,options=None,w=6):
        tk.Label(container,text=title,bg="#0e1823",fg="#e0e9f3").pack(side="left")
        x=tk.StringVar(value=value)
        if options:
            wid=ttk.Combobox(container,textvariable=x,values=options,state="readonly",width=w)
        else:wid=ttk.Entry(container,textvariable=x,width=w)
        wid.pack(side="left",padx=(4,9),ipady=2)
        controls.append((wid,"readonly" if options else "normal"))
        return x
    text("双目尺量补拍    /    长度一律填厘米", "#55ebcf",13,True)
    tally=text("",size=10)
    a=row()
    partition=field(a,"分组","开发",["开发","盲测"],5)
    band=field(a,"距离",first_band,["0.5 m","1 m","2 m","3 m"],6)
    scene=field(a,"相机位置",start,list(places),7)
    text("h  镜头圆心离地高度　 r  镜头正下方到箱底中心的地面距离",size=9)
    text("箱底中心在底面两条对角线交点。正对时量到近边再加半个进深。",size=9)
    a=row()
    height=field(a,"h",catalog.get("height_cm",""),w=7)
    distance=field(a,"r",catalog.get("range_cm",""),w=8)
    # A saved operator note cannot establish the current orientation of a stand.
    angle=field(a,"俯角 ° 不确定留空","",w=5)
    a=row()
    box=field(a,"实物",names[catalog.get("default","S")],list(by_name),7)
    dims=[field(a,t,"",w=5) for t in ("底长","底宽","高")]
    extra=text("表面有明显印字选印刷纸箱，棕色少字选素色纸箱，白色少字选纯白盒。",size=9)
    a=row()
    yaw=field(a,"偏转 °","0",w=5)
    mat=field(a,"外观","",SURFACE,8)
    light=field(a,"光照","正常",LIGHT,5)
    note=text("",fg="#ffd479")
    text("宽面正对填 0，斜摆填约 ±35，窄面正对填 90。",size=9)
    text("拍前核对尺量、完整入镜、无人无手。每点一次仅拍一组。",size=9)
    status=text("等待你填写尺量。无自动拍照。","#6adfc8",10,True)
    btn=tk.Button(pad,text="确认无人且已量好   ·   拍 8 对",bg="#54e4c2",fg="#061c25",
                  font=("Microsoft YaHei UI",11,"bold"),relief="flat",activebackground="#88f4d5",pady=7)
    btn.pack(fill="x",pady=5)
    text("盲测独立存入 "+str(private.parent)+"，只回传完成组数。",size=9)
    feedback=queue.Queue()
    busy=False
    cache={}
    current_box=None
    def refresh(*args):
        c=totals(base)
        s=["距离                  半米       1 米       2 米       3 米"]
        for key,title in (("dev_tune","开发补尺"),("blind_eval","盲测封存")):
            s.append(title+"          "+"       ".join(f"{c[key,b]}/{n}" for b,n in zip(BANDS,GOAL[key])))
        tally.config(text="\n".join(s))
        blind=partition.get()=="盲测"
        btn.config(bg="#ffce79" if blind else "#54e4c2")
        button_caption()
        note.config(text=progress(c,"blind_eval" if blind else "dev_tune",int(float(band.get().split()[0])*1000)))
    def change(*args):
        nonlocal current_box
        if current_box:cache[current_box]=[v.get() for v in dims]+[mat.get()]
        key=by_name[box.get()]
        current_box=(partition.get(),key)
        default=cache.get(current_box,[*examples.get(key,("","","")),presets.get(key,"纯白盒" if key=="X" else "")])
        for v,k in zip([*dims,mat],default):v.set(k)
    def clear_pose(*args):
        height.set("");distance.set("");angle.set("")
    scene.trace_add("write",clear_pose)
    def button_caption():
        action="封存" if partition.get()=="盲测" else "保存"
        pose=f"{yaw.get()}°" if yaw.get() else "请填角度"
        btn.config(text=f"确认无人 · {action}{box.get()}  {pose}  ·  8 对")
    def switch_band(*args):
        distance.set("")
        angle.set("")
        tier=int(float(band.get().split()[0])*1000)
        if partition.get()=="盲测":
            change()
            yaw.set("")
        else:
            done=totals(base)["dev_tune",tier]
            if done<len(DEVELOPMENT[tier]):
                key,az=DEVELOPMENT[tier][done]
                box.set(names[key])
                yaw.set(str(az))
            else:
                change()
                yaw.set("")
        refresh()
    band.trace_add("write",switch_band)
    partition.trace_add("write",switch_band)
    box.trace_add("write",change)
    change();refresh()
    submitted=None
    def run(info):
        try:
            collect(base,private,info)
        except Exception as err:
            why=str(err)
            msg="本次未通过。检查预览和静止状态，再点拍摄。"
            if "no group saved" in why:
                msg="没取满连续帧，请保持静止再拍。"
                if "motion" in why or "static" in why:msg="画面有移动或光照变动，保持静止后再拍。"
            elif isinstance(err,OSError):msg="连接或写入异常，请联系调试。"
            feedback.put((False,msg,type(err).__name__))
        else:feedback.put((True,"8 对通过完整性复核，已保存。","ok"))
    def submit():
        nonlocal busy,submitted
        if busy:return
        try:
            split="blind_eval" if partition.get()=="盲测" else "dev_tune"
            tier=int(float(band.get().split()[0])*1000)
            info=label(split,tier,by_name[box.get()],[v.get() for v in dims],height.get(),distance.get(),
                     yaw.get(),mat.get(),light.get(),places[scene.get()],angle.get())
            n=totals(base)[split,tier]
            if n>=GOAL[split][BANDS.index(tier)] and not messagebox.askyesno("已达数量","该档位数量已经足够。确定另拍一组新样本？",parent=root):return
        except (ValueError,KeyError) as e:
            status.config(text=str(e)[:31],fg="#ffcc78")
            return
        submitted=info
        busy=True
        for control,_ in controls:control.config(state="disabled")
        btn.config(state="disabled")
        status.config(text=partition.get()+" "+band.get()+"   拍摄中，请保持静止…",fg="#ffcc78")
        threading.Thread(target=run,args=(info,),daemon=False).start()
    def poll():
        nonlocal busy,submitted
        try:ok,msg,why=feedback.get_nowait()
        except queue.Empty:pass
        else:
            if ok:
                tier=submitted["dist_tier_mm"]
                mode=submitted["split"]
                count=totals(base)
                suggestion=next_view(count,tier,submitted["box_id"],submitted["yaw_note"]) if mode=="dev_tune" else None
                if suggestion:
                    obj,az=suggestion
                    box.set(names[obj])
                    yaw.set(str(az))
                    msg=f"8 对已存。下一组建议 {names[obj]} {az}°，请按实物确认。"
                else:
                    msg=progress(count,mode,tier)
                    if mode=="blind_eval":
                        yaw.set("")
                        if count[mode,tier]<GOAL[mode][BANDS.index(tier)]:
                            msg="盲测已封存。下一组换新姿态，按实际填写偏转。"
            submitted=None
            for control,state in controls:control.config(state=state)
            busy=False
            refresh()
            btn.config(state="normal")
            status.config(text=msg,fg="#5af1ce" if ok else "#ffb06d")
            if sys.stdout:print("accepted" if ok else "retry",why,flush=True)
        root.after(120,poll)
    def finish():
        if not busy:root.destroy()
    def hint(*args):
        if not busy:
            button_caption()
            status.config(text="检查实物、距离和朝向，点下方按钮。",fg="#6adfc8")
    for item in [partition,band,box,yaw,mat,light,height,distance,*dims]:
        item.trace_add("write",hint)
    hint()
    btn.config(command=submit)
    root.protocol("WM_DELETE_WINDOW",finish)
    root.geometry("+10+10")
    root.lift();root.attributes("-topmost",True)
    root.after(3500,lambda:root.attributes("-topmost",False))
    root.after(120,poll)
    root.mainloop()


if __name__=="__main__":main(sys.argv[1])
