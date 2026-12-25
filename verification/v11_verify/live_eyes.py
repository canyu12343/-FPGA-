"""Read-only foreground framing monitor for the real local workstation. RAM only."""
import json
import threading
import time
import tkinter as tk
import zlib
from http.client import HTTPConnection
from urllib.parse import quote
from PIL import Image, ImageTk
from collections import deque

def read_pair(v):
    n = int.from_bytes(v[:4], "little")
    if not 0 < n < 262144 or len(v) != n+4+640*480*7:
        raise ValueError("invalid packet length")
    m = json.loads(v[4:4+n])
    raw = v[4+n:]
    if not (m["live"] and m["available"] and m["source"] == "live" and m["frame"]["epoch"] in (97,98)
            and zlib.crc32(raw) == m["frame"]["crc"]):
        raise ValueError("invalid live source")
    return m, raw

def receive(slot, stop):
    c = HTTPConnection("127.0.0.1",18613, timeout=2)
    key = ""
    while not stop.is_set():
        try:
            c.request("GET","/live?align=0&after="+quote(key,safe=""),
                      headers={"X-OmniStereo":"osc9-v11"})
            r = c.getresponse()
            v = r.read(3000000)
            if r.status == 200 and r.getheader("Content-Type","").startswith("application/octet-stream"):
                m, raw = read_pair(v)
                key = m["key"]
                slot[0] = time.monotonic(), m, raw
            else:
                stop.wait(.008)
        except Exception:
            c.close()
            stop.wait(.2)
    c.close()

def compose(raw,mode,w,h):
    pair=Image.new("L",(2*w+12,h),16)
    for k,x in enumerate((0,w+12)):
        eye=Image.frombytes("L",(640,480),raw[mode+k::7])
        if w!=640:eye=eye.resize((w,h),Image.Resampling.BILINEAR)
        pair.paste(eye,(x,0))
    return pair


def main(*,floor_guide=False):
    root=tk.Tk()
    root.title("OmniStereo  |  FPGA 双目取景  ·  实时")
    root.configure(bg="#101922")
    w=int(min(640,root.winfo_screenwidth()*.46,(root.winfo_screenheight()-150)*2/3))//4*4
    h=w*3//4
    pane=tk.Canvas(root,width=2*w+12,height=h+86,highlightthickness=0,bg="#101922")
    pane.pack()
    root.resizable(False,False)
    root.geometry("+%d+%d"%(max(0,(root.winfo_screenwidth()-2*w-12)//2), max(0,(root.winfo_screenheight()-h-120)//2)))
    titles=[]
    pair=pane.create_image(0,40,anchor="nw")
    displayed=[ImageTk.PhotoImage(Image.new("L",(2*w+12,h))) for _ in range(2)]
    warning=pane.create_text(w+6,h//2+40,text="",font=("Microsoft YaHei UI",18,"bold"),
                             fill="#ffcc68",anchor="center")
    for x in [0,w+12]:
        titles.append(pane.create_text(x+10,20,anchor="w",font=("Microsoft YaHei UI",13,"bold"),fill="#f5fafc"))
        y=40+round(h*.71)
        pane.create_line(x+12,y,x+w-12,y,fill="#ffce60",width=2,dash=(9,6),tags="floor")
        pane.create_text(x+14,y-7,anchor="sw",text="棋盘中心",fill="#ffce60",
                         font=("Microsoft YaHei UI",10,"bold"),tags="floor")
        for a,b in [(-1,0),(0,-1)]:
            i=x+w//2; j=40+h//2
            pane.create_line(i-a*8,j-b*8,i+a*8,j+b*8,fill="#45f2c2",tags="guides")
        for i,a in [(x+w//10,1),(x+9*w//10,-1)]:
            for j,b in [(40+h//10,1),(40+9*h//10,-1)]:
                pane.create_line(i+a*18,j,i,j,i,j+b*18,fill="#45f2c2",width=2,tags="guides")
    status=pane.create_text(12,h+63,anchor="w",font=("Microsoft YaHei UI",11),fill="#54edce",text="正在连接实时工作站")
    pane.create_text(2*w+2,h+63,anchor="e",font=("Microsoft YaHei UI",10),fill="#ccd7e7",text="键盘 R 切换图像　G 辅助线　Esc 关闭")
    slot=[None]; stop=threading.Event()
    threading.Thread(target=receive,args=(slot,stop),daemon=True).start()
    mode=2 if floor_guide else 0
    last=None; log=0.; front=0; last_status=0.; stalled=False
    times=deque(); stats=[]; pauses=0; max_gap=0.; before=None
    def switch(event=None):
        nonlocal mode
        if event: mode=2-mode
        for item,label in zip(titles,("左目","右目")):
            pane.itemconfigure(item,text=label+"    "+("校正" if mode else "原图"))
        toggle.config(text="切到原图" if mode else "切到校正")
    def draw_target():
        pane.itemconfigure("floor",state="normal" if floor_guide else "hidden")
        target.config(text="隐藏棋盘黄线" if floor_guide else "显示棋盘黄线")
    def target_click():
        nonlocal floor_guide
        floor_guide=not floor_guide
        draw_target()
    def action(x,cmd,color):
        b=tk.Button(pane,command=cmd,font=("Microsoft YaHei UI",10,"bold"),
                    bg=color,fg="#102031",activebackground="#f1ffff",relief="flat",padx=10,pady=2)
        pane.create_window(x,20,window=b,anchor="e")
        return b
    toggle=action(w-8,lambda:switch(True),"#62e4c5")
    target=action(2*w+4,target_click,"#ffcf70")
    draw_target()
    def guides(event):
        pane.itemconfigure("guides",state="normal" if pane.itemcget("guides","state")=="hidden" else "hidden")
    def refresh():
        nonlocal last,log,front,last_status,stalled,pauses,max_gap,before
        data=slot[0]; now=time.monotonic()
        if not data or now-data[0]>.50:
            if last and not stalled:
                stalled=True; pauses+=1
                pane.itemconfigure(warning,text="暂停 · 上一对完整画面")
                pane.itemconfigure(status,text="没有新帧，保留上次取景",fill="#ffc674")
                times.clear()
            if data and now-data[0]>4. and last:
                pane.itemconfigure(pair,image="")
                pane.itemconfigure(warning,text="等待摄像头")
                last=None
        elif (data[0],mode)!=last:
            t,m,raw=data
            im=compose(raw,mode,w,h)
            # Prepare both eyes offscreen. Keep the front texture alive and
            # replace the combined pair with one canvas operation only.
            back=1-front
            displayed[back].paste(im)
            pane.itemconfigure(pair,image=displayed[back])
            front=back
            if stalled:
                pane.itemconfigure(warning,text="")
                stalled=False
            if not last or last[0]!=t:
                if before is not None:max_gap=max(max_gap,now-before)
                before=now
                times.append(now)
                while len(times)>2 and times[0]<now-2:times.popleft()
                stats.append(tuple(m["luma"]))
            last=(t,mode)
            rate=(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0.
            if now-last_status>.4:
                pane.itemconfigure(status,fill="#54edce",text=f"实拍  #{m['frame']['id']}     取景 {rate:.1f} FPS     两眼都要看到盒子四周")
                last_status=now
            if now-log>5:
                log=now
                if stats:
                    print("display",m["frame"]["id"],round(rate,2),"updates",len(stats),
                          "stalls",pauses,"max_ms",round(max_gap*1000,1),flush=True)
                stats.clear();pauses=0;max_gap=0.
        root.after(9,refresh)
    switch()
    root.bind("<Escape>",lambda event:root.destroy())
    root.bind("<r>",switch); root.bind("<g>",guides)
    root.bind("<R>",switch); root.bind("<G>",guides)
    root.attributes("-topmost",True)
    root.after(4000,lambda:root.attributes("-topmost",False))
    root.lift()
    refresh()
    try:root.mainloop()
    finally:stop.set()

if __name__=="__main__":
    main()
