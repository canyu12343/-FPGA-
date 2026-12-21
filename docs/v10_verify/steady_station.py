"""Identity-only window. Gaps reset the decoder immediately, not the display.

Keep the last committed raster between submissions for less than STALE.
A hold never re-enters the receiver, capture history, selector or solver.
"""
from station_meter import (Meter,ROOT,BASE,Profile,BufferedReceiver,STALE,cv2,Path,digest,
    fingerprint,SOURCE,read,report,new_run,need,dump,os,time,socket,argparse)
import threading
from contest_view_v9 import Dashboard,point_of_click,txt,BG,FG,GREEN,BLUE,SUB,YELLOW
from collections import deque

WINDOW="OmniStereo   /   PG200   /   LIVE Q6"
def transition(now,last,empty):
    if last is None:return "idle" if empty else "clear"
    diff=now-last
    if diff<0 or diff>=STALE:return "idle" if empty else "clear"
    return "hold" if diff>=.100 else "visible"

def footer(image,elapsed,received,shown,errors,age):
    image[944:]=BG
    txt(image,32,960,"C 切换颜色     点选视差图读取当前像素     Esc 退出",17,SUB,False,535)
    txt(image,574,960,f"累计完整 {received}     已显示 {shown}     缺包帧 {errors}",17,BLUE,False,678)
    if age is not None:
        txt(image,1568,960,f"上一完整帧   {round(1000*age)} ms",17,YELLOW,True,290,True)
    else:
        txt(image,1568,960,"未标定   /   仅显示像素视差",17,SUB,False,290,True)

def live(seconds):
    need(0<=seconds<=7200 and Path(cv2.__file__).resolve().is_relative_to(ROOT/".sim_out/v10/osc9_gui")
         and "WIN32UI" in cv2.getBuildInformation(),"local Windows desktop required")
    cv2.setNumThreads(1)
    cv2.setUseOptimized(True)
    drv=digest(Path(__file__))
    hashes=fingerprint()
    config=Profile()
    rx=BufferedReceiver(config)
    view=Dashboard(None)
    view.base[944:]=BG
    changed=[False]
    def mouse(event,x,y,flags,user):
        if event==cv2.EVENT_LBUTTONDOWN:
            view.uv=point_of_click(x,y)
            changed[0]=True
    t=time.perf_counter()
    cv2.namedWindow(WINDOW,cv2.WINDOW_NORMAL|cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(WINDOW,1280,800)
    cv2.setMouseCallback(WINDOW,mouse)
    blank=view.draw(None)
    footer(blank,0,0,0,0,None)
    cv2.imshow(WINDOW,blank)
    cv2.waitKeyEx(1)
    stop=threading.Event()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        sock.settimeout(.045)
        sock.bind(("",SOURCE[1]))
        at=time.perf_counter()
        d=new_run()
        print(d,flush=True)
        session=Meter(d,config,None,source="udp_gui")
        with (d/"submissions.jsonl").open("x",encoding="ascii",buffering=1) as fp:
            session.timeline=fp
            print("START",t,"udp_gui",os.getpid(),flush=True)
            thread=threading.Thread(target=rx.run,args=(sock,stop),daemon=True,name="OSC9-Rx")
            thread.start()
            reads,draws=deque(),deque()
            error=""
            last=None
            empty=True
            holds=clears=0
            next_update=0.
            render=None
            t_ui=0.
            metrics=(0.,0.)
            try:
                while True:
                    now=time.perf_counter()
                    if seconds and now-t>=seconds:break
                    if rx.closed:raise RuntimeError(rx.failure or "receiver_closed")
                    idx=len(session.rows)
                    session.collect(rx)
                    for row in session.rows[idx:]:reads.append(row["seconds"])
                    gen,frames,_,counts=rx.read(now)
                    f=frames[-1] if frames else None
                    arrived=bool(f and (last is None or f["seconds"]>last["seconds"]))
                    if arrived:
                        last=f
                        changed[0]=True
                    now=time.perf_counter()
                    for seq in (reads,draws):
                        while seq and seq[0]<=now-3.:seq.popleft()
                    if now>=t_ui:
                        window=max(.5,min(3.,now-at))
                        metrics=(len(reads)/window,len(draws)/window)
                        t_ui=now+.30
                    state=transition(now,last["seconds"] if last else None,empty)
                    lost=counts.get("incomplete",0)
                    if state=="clear":
                        last=render=None
                        empty=True
                        view.uv=None
                        cv2.imshow(WINDOW,blank)
                        session.shown(None)
                        clears+=1
                    elif state in ("visible","hold") and changed[0]:
                        image=view.draw(last)
                        image[12:75,1148:]=BG
                        txt(image,1568,32,f"接收 {metrics[0]:.1f}    显示 {metrics[1]:.1f} FPS",20,GREEN,True,390,True)
                        footer(image,now-at,len(session.rows),session.rendered+int(arrived),lost,
                               now-last["seconds"] if state=="hold" else None)
                        if time.perf_counter()-last["seconds"]<STALE:
                            cv2.imshow(WINDOW,image)
                            before=session.rendered
                            session.shown(last)
                            if session.rendered>before:draws.append(time.perf_counter())
                            render=image
                            empty=False
                            next_update=last["seconds"]+.1
                    elif state=="hold" and now>=next_update and render is not None:
                        footer(render,now-at,len(session.rows),session.rendered,lost,now-last["seconds"])
                        cv2.imshow(WINDOW,render)
                        holds+=1
                        next_update=now+.07
                    changed[0]=False
                    k=cv2.waitKeyEx(1)
                    if k==27 or cv2.getWindowProperty(WINDOW,cv2.WND_PROP_VISIBLE)<1:break
                    if k in (ord("c"),ord("C")):
                        view.choose(view.index+1)
                        changed[0]=True
            except KeyboardInterrupt:pass
            except Exception as exc:error=str(exc) or type(exc).__name__
            finally:
                stop.set()
                thread.join(2)
                end=time.perf_counter()
                if thread.is_alive():error="receiver_did_not_stop"
                if rx.failure:error=rx.failure
                cv2.destroyAllWindows()
                session.finish(rx,end,error)
        obj=dict(start=t,bind=at,source="udp_gui",session=d.name,requested_s=seconds,hashes=hashes,
                 cv=cv2.__version__,driver=drv,summary=digest(d/"summary.json"),proof=digest(d/"submissions.jsonl"),
                 age_refreshes=holds,blank_transitions=clears,display_only=True)
        with (d/"meter.json").open("x",encoding="utf-8") as f:f.write(dump(obj)+"\n")
    return verify(d.name)

def verify(name):
    info=report(name)
    m=read(BASE/name/"meter.json")
    need(info["clears"]==m["blank_transitions"] and m["driver"]==digest(Path(__file__)),"launch evidence")
    return dict(info,age_refreshes=m["age_refreshes"],bind_ms=1000*(m["bind"]-m["start"]))
def test():
    need(transition(2,None,True)=="idle" and transition(1,1,False)=="visible","waiting")
    need(transition(1.19,1,False)=="hold" and transition(1.31,1,False)=="clear","stale")
    need(transition(1.8,1,True)=="idle" and transition(1,2,False)=="clear","one clear")
    frame=Dashboard(None).draw(None)
    for age in (None,.123):footer(frame,0,84000,83998,2325,age)
    print("PASS blank, hold, expiry, future and footer")
if __name__=="__main__":
    ap=argparse.ArgumentParser()
    g=ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--seconds",type=int)
    g.add_argument("--audit")
    g.add_argument("--test",action="store_true")
    ap.add_argument("--gui",action="store_true")
    a=ap.parse_args()
    if a.test:test()
    else:
        need(a.audit or a.gui,"GUI only")
        r=verify(a.audit) if a.audit else live(a.seconds)
        print(dump(r),flush=True)
        if not r["transport"]:raise SystemExit(2)

