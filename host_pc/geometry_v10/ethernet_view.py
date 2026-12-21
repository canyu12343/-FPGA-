"""OSV8 live-only diagnostic display, full-pair rate and row loss.
No sample import, replay, writable camera images, metrology or filler pixels.
"""
import sys,threading,time,socket,collections,json,tkinter as tk
from pathlib import Path
from PIL import Image,ImageTk
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from udp_cam_v8 import Frames,W,H,SOURCE,PORT,HEADER
now=time.perf_counter
class Video:
    def __init__(self):
        self.stop=threading.Event()
        self.preview=None
        self.stats={}
        self.last=0.
        self.times=collections.deque(maxlen=180)
        self.frames=0
        self.packets=0
        self.error=None
        self.bound=False
        self.interruptions=0
    def reader(self):
        try:
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
                s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
                s.bind(("",PORT))
                s.settimeout(.08)
                self.bound=True
                r=Frames()
                while not self.stop.is_set():
                    try:p,peer=s.recvfrom(2048)
                    except socket.timeout:
                        if r.fid is not None:
                            # Missing traffic invalidates all partial frames. A
                            # reset can restart the hardware counter from zero.
                            self.interruptions+=1
                            r=Frames()
                            self.preview=None
                            self.times.clear()
                        continue
                    if peer!=(SOURCE,PORT):continue
                    self.packets+=1
                    a=r.push(p)
                    if a:
                        stamp=now()
                        self.frames+=1
                        self.times.append(stamp)
                        self.last=stamp
                        self.preview=stamp,a
                        self.stats=r.counts.copy()
                    elif self.packets%240==0:self.stats=r.counts.copy()
        except Exception as exc:self.error=str(exc)
def main():
    root=tk.Tk()
    root.title("OmniStereo PG200 | LIVE VGA | 52008")
    root.configure(bg="#112831")
    panel=tk.Frame(root,bg="#112831")
    panel.pack(fill="x",padx=16,pady=8)
    tk.Label(panel,text="OmniStereo    /    双目实时监视    ·    VGA  640 × 480",font=("Microsoft YaHei UI",14,"bold"),
             fg="white",bg="#112831").pack(side="left")
    speed=tk.Label(panel,text="-- FPS",font=("Consolas",22,"bold"),fg="#68edca",bg="#112831")
    speed.pack(side="right")
    width=min(1280,root.winfo_screenwidth()-110)
    height=int(width*3/8)
    area=tk.Canvas(root,width=width,height=height,bg="#071920",highlightthickness=0)
    area.pack(padx=12)
    target=area.create_image(0,0,anchor="nw")
    note=area.create_text(width/2,height/2,text="",fill="#c5dce2",font=("Microsoft YaHei UI",16))
    area.create_line(width//2,0,width//2,height,fill="#426975")
    for x,s in ((12,"左眼 L"),(width//2+12,"右眼 R")):
        area.create_rectangle(x,12,x+70,40,fill="#0b2531",outline="")
        area.create_text(x+35,26,text=s,font=("Microsoft YaHei UI",10),fill="#c5e4e9")
    foot=tk.Label(root,font=("Microsoft YaHei UI",11),fg="#bfd5d8",bg="#112831",anchor="w")
    foot.pack(fill="x",padx=16,pady=12)
    rx=Video()
    t=threading.Thread(target=rx.reader,daemon=True)
    t.start()
    start=printed=now()
    shown=0
    old=-1
    ui=collections.deque(maxlen=160)
    photo=None
    def refresh():
        nonlocal printed,photo,shown,old
        current=now()
        pkt=rx.preview
        live=pkt is not None and 0<=current-pkt[0]<.35
        if live and pkt[0]!=old:
            old,(seq,b)=pkt
            pic=Image.new("L",(1280,480))
            pic.paste(Image.frombytes("L",(W,H),b[::2]),(0,0))
            pic.paste(Image.frombytes("L",(W,H),b[1::2]),(W,0))
            if width!=1280:pic=pic.resize((width,height))
            photo=ImageTk.PhotoImage(pic)
            area.itemconfig(target,image=photo)
            area.itemconfig(note,text="")
            shown+=1
            ui.append(now())
        if not live:
            area.itemconfig(target,image="")
            area.itemconfig(note,text=rx.error or ("等待完整双目帧  ·  缺行帧不显示" if rx.packets else "等待开发板 UDP 52008"))
        fps=sum(1 for v in rx.times.copy() if current-2<v<=current)/2 if live else 0.
        draw=sum(1 for v in ui if current-2<v<=current)/2 if live else 0.
        speed.config(text=f"{fps:4.1f} FPS")
        a=rx.stats
        foot.config(text=f"完整接收 {rx.frames:,} 对    显示 {draw:.1f} FPS    收包 {rx.packets:,}    缺行 {a.get('lost_rows',0):,}    跳帧 {a.get('skipped',0)}     |    UDP 52008    Esc 退出")
        if current-printed>=1:
            print(json.dumps(dict(elapsed=current-start,whole=rx.frames,drawn=shown,packets=rx.packets,stats=a,
                                  rate2=fps,draw2=draw,live=live,interruptions=rx.interruptions,err=rx.error)),flush=True)
            printed=current
        root.after(9,refresh)
    def close(*args):
        rx.stop.set()
        root.destroy()
    root.bind("<Escape>",close)
    root.protocol("WM_DELETE_WINDOW",close)
    root.after(1,refresh)
    root.lift()
    root.mainloop()
    rx.stop.set()
    t.join(.5)
if __name__=="__main__":main()
