"""PG200 OSC9 competition station. Only live PG200 UDP packets can feed the display or solver.
Use --headless --seconds 15 to obtain a whole-session receipt. Requires the OSC9 bitstream.
"""
from workstation_depth_v9 import ProfileLock,cv2,np,STALE
from contest_record_v9 import Receiver,save_sample,export_cloud,new_run,dump,sample_id
from station_session_v9 import Session
from contest_geometry_v9 import at_pixel,bound_model
from station_motion_v9 import measure
from surface_compete_v9 import locate,METHOD
from surface_stream_v9 import SurfaceLane
from contest_epipolar_v9 import compare
from udp_contest_v9 import SOURCE,Profile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import argparse,time,threading,socket,sys,math

MAIN="OmniStereo   /   PG200   +   OSC9"
CLOUD="OmniStereo   /   Point cloud"
MOVE={ord("i"):(0,-1),ord("k"):(0,1),ord("j"):(-1,0),ord("l"):(1,0),
      2424832:(-1,0),2490368:(0,-1),2555904:(1,0),2621440:(0,1)}


def profile(lock):
    if not lock:return Profile()
    p=lock.profile
    return Profile(p.width,p.height,p.calib_id,p.epoch,p.swap)


def sample(folder,frame,lock):
    if lock:lock.check()
    name=save_sample(folder,frame)
    msg=dict(kind="saved",frame=frame["frame_id"],name=name)
    if lock:
        try:msg.update(export_cloud(folder,name,frame,lock.cam))
        except ValueError as e:msg["cloud_unavailable"]=str(e)
        lock.check()
    return msg


class LiveSurface:
    """Only calibrated snapshots are eligible. A proposal is attached to exactly one raster."""
    def __init__(self,lock,session,witness=None):
        self.lock=lock
        self.session=session
        self.witness=witness
        self.key=None
        self.result=None

    def key_for(self,gen,f):
        p=self.lock.profile
        if not p.calib_id or (f["calib_id"],f["cfg_epoch"],f["width"],f["height"],f["flags"],f["frac"])!=(
                p.calib_id,p.epoch,640,480,p.flags|1,6):
            raise ValueError("wrong_profile")
        c=f["certificate"]
        if (abs(c["dt_cyc"])>min(c["line_l"],c["line_r"]) or abs(f["dline"])>1 or
                min(c["line_l"],c["line_r"])<16 or abs(c["line_l"]-c["line_r"])>4):
            raise ValueError("out_of_sync")
        return gen,sample_id(f)

    def compute(self,f):
        # Arrays may be interleaved views into seven-byte hardware pixels.
        left,right,q,c=(np.ascontiguousarray(f[k]) for k in ("left","right","disp_q","conf"))
        return locate(q,c,self.lock.cam,(left,right))

    def publish(self,key,f,result):
        if key!=self.key_for(key[0],f):raise ValueError("changed_location_frame")
        self.lock.check()
        elapsed=time.perf_counter()-f["seconds"]
        if not 0<=elapsed<STALE:
            result=dict(kind="visible_surface",found=False,reason="stale",ms=result["ms"],kernel=result["kernel"])
        # Distinct clock domains. Deliberately do not invent an end-to-end timestamp.
        result.update(detector=METHOD,frame_key=key[1],capture_to_commit_ms=f["certificate"]["commit_ms"],
                      last_packet_to_result_ms=round(elapsed*1000,3),end_to_end_ms=None)
        if result["found"]:result.setdefault("evidence","q6_component")
        self.session.action(result)
        if self.witness and result["found"]:self.witness.submit(f,result)
        self.key,self.result=key,result
        return result

    def read(self,gen,f):
        if not self.lock or f is None:
            self.key=self.result=None
            return None
        key=self.key_for(gen,f)
        if key==self.key:return self.result
        return self.publish(key,f,self.compute(f))


class Tasks:
    """Bounded computation. Results belong to a named sample and never paint on a newer image."""
    def __init__(self,pool,session,lock,auto=False):
        self.pool=pool
        self.session=session
        self.lock=lock
        self.auto=auto
        self.gen=None
        self.result=None
        self.future=None
        self.last=None
        self.notice=""
        self.until=0.
        self.last_checker=None
        self.manual=None
        self.fit_pair=self.fit_input=None
        self.export_job=None
        self.exported=set()

    def say(self,msg):
        self.notice=msg
        self.until=time.perf_counter()+4.5

    def text(self):
        if self.notice and time.perf_counter()<=self.until:return self.notice
        if self.future:return {"fit":"拟合当前样本","checker":"计算双目棋盘误差","save":"正在写入样本"}[self.kind]
        if self.auto:return "连续测量已开启"
        return "I J K L 微移读数" if self.lock else "诊断模式  /  不显示毫米值"

    def bind(self,gen):
        if gen!=self.gen:
            self.gen=gen
            self.last=self.result=self.manual=None
            self.fit_pair=self.fit_input=None
            self.notice=""
            self.last_checker=None

    def request(self,kind,frames,n=1,manual=True):
        if not frames:
            self.say("没有可用的完整帧")
            return
        if kind=="fit" and not self.lock:
            self.say("需要通过审核的实测标定")
            return
        if self.future:
            # An operator request waits for the current calculation, not for an old frame.
            if manual:
                self.manual=(kind,n)
                self.say("当前任务结束后读取最新样本")
            return
        if len(frames)<n:
            self.say(f"连续帧不足 {len(frames)} / {n}")
            return
        f=frames[-1]
        key=(f["frame_id"],f["certificate"]["tick"])
        if kind=="checker" and key==self.last_checker:
            self.say("本帧已检查")
            return
        if self.lock:self.lock.check()
        self.issued=self.gen
        self.kind=kind
        self.target=key
        self.notice=""
        self.start=time.perf_counter()
        if kind=="fit":
            if manual:self.result=self.fit_pair=None
            self.fit_input=tuple(frames[-n:])
            self.last=key
            self.future=self.pool.submit(measure,self.fit_input,self.lock,numeric="cached")
        elif kind=="checker":
            self.last_checker=key
            self.future=self.pool.submit(compare,f)
        elif kind=="save":
            self.future=self.pool.submit(sample,self.session.folder,f,self.lock)
        else:raise ValueError("action")

    def export(self,frozen):
        from contest_model_v9 import name_of,save_bundle
        if not frozen or not self.lock:
            self.say("先按 U 查看前景点或按 B 查看拟合")
            return
        frame,fit,inputs=frozen
        if (name_of(fit) if fit is not None else inputs.name) in self.exported:
            self.say("当前冻结样本已保存")
            return
        if self.export_job:
            self.say("正在写入上一组数据")
            return
        if fit is None:
            from foreground_bundle_v9 import save
            self.export_job=self.pool.submit(save,self.session,frame,inputs,self.lock)
            self.say(f"保存前景点  #{frame['frame_id']}")
            return
        self.export_job=self.pool.submit(save_bundle,self.session,inputs,fit,self.lock)
        self.say(f"保存冻结测量  #{fit['last']}")

    def poll(self,gen,frames,closing=False):
        self.bind(gen)
        if not frames:
            # A timeout may be observed before the receiver advances its generation.
            # Late results must stay invalid even if reception resumes in that gap.
            self.result=self.manual=self.fit_pair=None
            if self.future is not None and self.kind=="fit":self.issued=None
        if self.export_job and (closing or self.export_job.done()):
            job,self.export_job=self.export_job,None
            try:
                evidence=job.result()
            except Exception as exc:
                self.session.action(dict(kind="error",action="model",reason=str(exc)[:200]))
                self.say("未能保存冻结数据，请检查输出目录")
                self.lock.check()
            else:
                self.session.action(evidence)
                self.exported.add(evidence["directory"])
                if evidence["kind"]=="saved_foreground":
                    self.say(f"已保存原帧 #{evidence['frame']} 和 {evidence['points']:,} 个前景点")
                else:self.say(f"已保存测量 #{evidence['frame']}  ·  {evidence['n']} 帧与点云")
        if self.future is not None and (closing or self.future.done()):
            task,self.future=self.future,None
            try:r=task.result()
            except Exception as exc:
                if self.lock:self.lock.check()
                r=dict(kind="error",action=self.kind,frame=self.target[0],reason=str(exc)[:200])
            r.setdefault("kind","box")
            r["superseded"]=self.issued!=gen or not frames
            if self.kind=="fit":
                fit_input,self.fit_input=self.fit_input,None
                self.fit_pair=None
                if not r["superseded"] and "dimensions_mm" in r:
                    if (not fit_input or not bound_model(fit_input[-1],r) or
                        [sample_id(a) for a in fit_input]!=[tuple(k) for k in r["frame_keys"]]):
                        raise ValueError("fit_frame_identity")
                    self.fit_pair=(fit_input[-1],r,fit_input)
            r["host_elapsed_ms"]=round(1000*(time.perf_counter()-self.start),3)
            self.session.action(r)
            if not r["superseded"]:
                if self.lock:self.lock.check()
                if r["kind"]=="error":
                    self.result=None
                    self.say("请求未完成  "+r["reason"])
                elif self.kind=="fit":
                    self.result=r
                elif self.kind=="checker":
                    if "rectified" in r:
                        p,q=r["raw"]["p95_abs_px"],r["rectified"]["p95_abs_px"]
                        self.say(f"竖差 P95  {p:.2f} → {q:.2f} px"+("" if r["eligible"] else "  仅诊断"))
                    else:self.say("未测得竖差  "+r.get("reason",""))
                else:self.say(f"已保存 #{r['frame']}"+(f"  ·  {r['points']:,} 点" if "points" in r else ""))
        if closing or self.future or not frames:return
        if self.manual:
            op,n=self.manual
            self.manual=None
            self.request(op,frames,n)
        elif self.auto and self.lock:
            f=frames[-1]
            if self.last!=(f["frame_id"],f["certificate"]["tick"]):
                self.request("fit",frames,manual=False)


def main_loop(sock,lock,cfg,session,rx,timeout):
    from contest_view_v9 import Dashboard,PointView,point_of_click
    stop=threading.Event()
    thread=threading.Thread(target=rx.run,args=(sock,stop),daemon=True,name="OSC9-Rx")
    gui=not cfg.headless
    cloud=bool(cfg.cloud)
    cloud_open=False
    frozen=None
    cloud_key=None
    cam=lock.cam if lock else None
    if gui:
        dash=Dashboard(cam)
        point=PointView()
    first=time.perf_counter()
    seen=visible=marker=None
    changed=True
    gen,frames=rx.gen,()
    ui_last=check_last=cloud_last=0.
    error=""
    displayed=marked_location=None
    pick=None
    def on_main(event,x,y,flags,_):
        nonlocal pick
        if event==cv2.EVENT_LBUTTONDOWN and displayed is not None:
            uv=point_of_click(x,y)
            if uv is not None:pick=(displayed,uv)

    def select(f,uv):
        dash.uv=uv
        target=at_pixel(f,*uv,cam)
        session.action(dict(kind="point",sample=target,crc32=f["crc32"],tick=f["certificate"]["tick"]))

    if gui:
        cv2.namedWindow(MAIN,cv2.WINDOW_NORMAL|cv2.WINDOW_KEEPRATIO)
        cv2.resizeWindow(MAIN,1280,800)
        cv2.setMouseCallback(MAIN,on_main)
    thread.start()
    with ThreadPoolExecutor(max_workers=1) as pool, ThreadPoolExecutor(max_workers=1,thread_name_prefix="OSC9-Locate") as spatial, \
            ThreadPoolExecutor(max_workers=1,thread_name_prefix="OSC9-Preview") as preview:
        jobs=Tasks(pool,session,lock,cfg.continuous)
        witness=None
        lane=None
        try:
            if getattr(cfg,"latency_port",None):
                if not lock:raise ValueError("uncalibrated")
                from contest_latency_v9 import Witness
                witness=Witness(cfg.latency_port)
            surface=LiveSurface(lock,session,witness)
            lane=SurfaceLane(spatial,surface)
            while True:
                now=time.perf_counter()
                if rx.closed:raise RuntimeError(rx.failure or "receiver_closed")
                if lock and now-check_last>=.5:
                    lock.check()
                    check_last=now
                if timeout and now-first>=timeout:break
                gen,frames,fps,counts=rx.read(now)
                hw=session.collect(rx)
                f=frames[-1] if frames else None
                if gen!=seen:
                    seen=gen
                    if gui:
                        point.reset()
                        dash.uv=None
                        pick=None
                        displayed=marked_location=None
                        frozen=None
                    changed=True
                if f is None:
                    if gui and frozen is not None:
                        point.reset()
                        changed=True
                    frozen=None
                jobs.poll(gen,frames)
                if witness:witness.drain(session)
                shown,target=lane.poll(gen,frames)
                f=shown[-1] if shown else None
                if f is not None and target is not None:
                    # A link reset or timeout during calculation invalidates this snapshot.
                    current,recent,_,_=rx.read(time.perf_counter())
                    if current!=gen or not recent:continue
                if not gui:
                    stop.wait(.002 if lock else .012)
                    continue
                panel_note=point.poll_panel(frozen,lock)
                if panel_note:
                    jobs.say(panel_note)
                    changed=True
                if pick is not None:
                    marked,uv=pick
                    pick=None
                    if f is not None and marked["generation"]==f["generation"]:
                        select(marked,uv)
                        changed=True
                keyid=(gen,f["certificate"]["tick"],target is not None) if f is not None else (gen,None)
                if changed or keyid!=visible or now-ui_last>.25:
                    note=jobs.text()
                    if witness and not jobs.future and now>jobs.until:note=witness.note()
                    if not f and counts:
                        note=f"缺帧 {counts.get('missing',0)}    CRC {counts.get('crc',0)}    格式 {counts.get('metadata',0)}"
                    screen=dash.draw(f,hw,fps,note,jobs.result,bool(jobs.future),jobs.auto,target=target)
                    cv2.imshow(MAIN,screen)
                    session.shown(f)
                    displayed=f
                    marked_location=target
                    visible=keyid
                    ui_last=now
                if cloud and not cloud_open:
                    cv2.namedWindow(CLOUD,cv2.WINDOW_NORMAL|cv2.WINDOW_KEEPRATIO)
                    cv2.resizeWindow(CLOUD,1100,677)
                    cv2.setMouseCallback(CLOUD,point.mouse)
                    cloud_open=True
                    changed=True
                if cloud and (changed or now-cloud_last>.050):
                    source,model=frozen[:2] if frozen else (f,None)
                    observed=frozen[2] if frozen and model is None else None
                    sig=(sample_id(source) if source else None,model is not None,observed is not None,point.surface_only,point.observation_mode,
                         point.yaw,point.pitch,point.zoom,None if point.pivot is None else tuple(point.pivot),
                         dash.index,dash.uv if not model else None,point.caliper.active,point.caliper.update)
                    if changed or cloud_key!=sig:
                        cv2.imshow(CLOUD,point.draw(source,dash,step=1 if frozen else 2,model=model,observed=observed))
                        cloud_key=sig
                    cloud_last=now
                changed=False
                key=cv2.waitKeyEx(1)
                if point.caliper.pending:
                    current,recent,_,_=rx.read(time.perf_counter())
                    if lock and frozen and recent and current==gen==frozen[0]["generation"]:
                        lock.check()
                        for action in point.caliper.pop(frozen,cam,point.observation_mode):
                            session.action(action)
                    else:point.caliper.clear()
                if key==27 or cv2.getWindowProperty(MAIN,cv2.WND_PROP_VISIBLE)<1:break
                if cloud_open and cv2.getWindowProperty(CLOUD,cv2.WND_PROP_VISIBLE)<1:
                    cloud=cloud_open=False
                    frozen=None
                    point.reset()
                if key==-1:continue
                changed=True
                if 65<=key<=90:key+=32
                if key in MOVE and f is not None:
                    dx,dy=MOVE[key]
                    x,y=dash.uv or (320,240)
                    select(f,(max(0,min(639,x+dx)),max(0,min(479,y+dy))))
                if key==ord("c"):dash.choose(dash.index+1)
                if key==ord("p"):
                    cloud=not cloud
                    frozen=None
                    point.reset()
                    if not cloud and cloud_open:
                        cv2.destroyWindow(CLOUD)
                        cloud_open=False
                if key==ord("u"):
                    if frozen and frozen[1] is None:
                        frozen=None
                        point.reset()
                    else:
                        from foreground_bundle_v9 import freeze
                        current,recent,_,_=rx.read(time.perf_counter())
                        if (not lock or not displayed or not marked_location or not marked_location.get("found")
                                or not recent or displayed["generation"]!=current or
                                not 0<=time.perf_counter()-displayed["seconds"]<STALE):
                            jobs.say("请等当前帧出现可信目标框再按 U")
                        else:
                            try:area=freeze(displayed,marked_location,lock)
                            except ValueError:
                                lock.check()
                                jobs.say("当前帧的前景证据不足，未生成局部点云")
                            else:
                                frozen=(displayed,None,area)
                                cloud=True
                                point.focus_samples(area.points,cam)
                                jobs.say("已冻结前景   Y 手动两点量距   H 切层   O 复核中心")
                if key==ord("b"):
                    if frozen and frozen[1] is not None:
                        frozen=None
                        point.reset()
                    elif f is not None and jobs.fit_pair:
                        frozen=jobs.fit_pair
                        cloud=True
                        point.focus(frozen[1],cam)
                    else:jobs.say("先按 M 或 F 获得有效的箱体测量")
                if key==ord("m"):jobs.request("fit",shown)
                if key==ord("f"):jobs.request("fit",shown,8)
                if key==ord("s"):jobs.request("save",shown)
                if key==ord("v"):jobs.export(frozen)
                if key==ord("y"):
                    if point.panel.pending is not None:jobs.say("请先等当前复核完成或取消")
                    else:jobs.say(point.caliper.toggle(frozen,cam,point.observation_mode))
                if key==ord("n"):jobs.say(point.toggle_panel(preview,frozen,lock))
                if key==ord("o"):jobs.say(point.toggle_panel(preview,frozen,lock,4))
                if key==ord("h") and frozen:
                    if frozen[1] is not None:
                        point.surface_only=not point.surface_only
                    else:
                        try:
                            lock.check()
                            point.switch_observations(frozen[0],frozen[2],cam)
                            lock.check()
                        except (ValueError,cv2.error):
                            point.reset()
                            lock.check()
                            jobs.say("点层复核未通过，保留原筛选")
                    changed=True
                if key==ord("e"):jobs.request("checker",shown)
                if key==ord("t"):
                    if lock:jobs.auto=not jobs.auto
                    else:jobs.say("需要通过审核的实测标定")
                if key==ord("a"):point.turn(-.10,0)
                if key==ord("d"):point.turn(.10,0)
                if key in (ord("="),ord("+")):point.magnify(1.12)
                if key==ord("-"):point.magnify(1/1.12)
                if key==ord("r"):point.reset()
                if key==ord("g") and dash.uv and f is not None and frozen is None:
                    p=at_pixel(f,*dash.uv,cam)
                    if "z_mm" in p:point.pivot=np.array([p["x_mm"],p["y_mm"],p["z_mm"]],dtype="f")
        except KeyboardInterrupt:pass
        except Exception as exc:
            error=str(exc) or type(exc).__name__
        finally:
            stop.set()
            thread.join(2.)
            end=time.perf_counter()
            if gui:
                point.panel.clear()
                cv2.destroyAllWindows()
            if thread.is_alive():error="receiver_did_not_stop"
            if rx.failure:error=rx.failure
            if lane:
                try:
                    gen,frames,_,_=rx.read(time.perf_counter())
                    lane.poll(gen,frames if not error else (),closing=True)
                except Exception as exc:error=str(exc) or type(exc).__name__
            try:
                if witness:session.witness=witness.close(session)
                jobs.poll(gen,frames,closing=True)
                if lock:lock.check()
            except Exception as exc:error=str(exc) or type(exc).__name__
    return session.finish(rx,end,error)


def run(a):
    lock=ProfileLock(a.profile,a.calibration,a.audit) if a.profile else None
    p=profile(lock)
    if a.buffered:
        from contest_native_v9 import BufferedReceiver
        rx=BufferedReceiver(p)
    else:rx=Receiver(p)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        sock.bind(("",SOURCE[1]))
        sock.settimeout(.045)
        folder=new_run(a.out)
        session=Session(folder,p,lock,source="udp_headless" if a.headless else "udp_gui",detector=METHOD)
        print(folder,flush=True)
        out=main_loop(sock,lock,a,session,rx,a.seconds)
    print(dump(out))
    if not out["frames"] or not out["passed_transport"] and (a.headless or any(
       x not in {"under_10s_or_301_frames","capture_under_30","receive_under_29_5","stale"} for x in out["issues"])):
        return 2
    return 0


def parse(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    for k in ("profile","calibration","audit","out"):ap.add_argument("--"+k,type=Path)
    for k in ("headless","cloud","continuous","buffered"):ap.add_argument("--"+k,action="store_true")
    ap.add_argument("--seconds",type=float,default=0.)
    ap.add_argument("--latency-port",help="Optional OSC9 live witness on a local serial port (e.g. COM9).")
    a=ap.parse_args(argv)
    if not math.isfinite(a.seconds) or a.seconds<0 or (a.headless and (a.seconds<=0 or a.cloud)):
        ap.error("use a finite positive --seconds in --headless mode, without --cloud")
    if any((a.profile,a.calibration,a.audit,a.continuous,a.cloud,a.latency_port)) and not all((a.profile,a.calibration,a.audit)):
        ap.error("measurement and cloud need --profile, --calibration and --audit together")
    return a


if __name__=="__main__":
    sys.exit(run(parse()))
