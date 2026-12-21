"""Bounded live VGA health check. Numeric records only, no replay or register writes.

The live wire's identity grid cannot provide metric output. UART C1 confirms
exposure and per-frame sums, not the correctness of the reconstructed depth.
"""
from meter_compare import (ROOT,sys,Path,need,time,cv2,np,Profile,LocalReceiver,serial,derived,
                           summary,Session,SOURCE,new_run,threading,socket,audit,dump,digest,signature)
from geometry_v10.stream_dashboard import signed_support
from datetime import datetime
from collections import Counter
import argparse,statistics

def compare(rows,serial_rows,counts):
    active=[q for q in serial_rows if q["kind"]=="commit"]
    by={t["pair"]:t for t in active}
    errors=Counter()
    if not active:return dict(confirmed=False,checked=0,errors={"no_crc_commits":1})
    if len(by)!=len(active) or serial.gaps(active).get("reset_or_reorder"):
        errors["ambiguous_commit"]+=1
    if counts.get("crc_error") or counts.get("malformed"):errors["invalid_serial"]+=1
    used=[]
    for v in rows:
        c=by.get(v["frame"])
        if c is None:
            errors["no_match"]+=1
            continue
        for eye in ("l","r"):
            if v["mean_"+eye]!=round(c["y_"+eye]*192):errors["mean_"+eye]+=1
            if v["clip_"+eye]!=round(c["saturated_"+eye]*192):errors["saturation_"+eye]+=1
        if v["fg"]!=c["fg_pixels"]:errors["foreground"]+=1
        if bool(v["loc_error"])!=bool(c["loc_errors"]):errors["locator"]+=1
        if not (c["verified"] and c["vts_lock"] and c["decision"]&128):errors["lock"]+=1
        used.append(c)
    if len(used)<15:errors["few_samples"]+=1
    return dict(confirmed=not errors,errors=dict(errors),checked=len(used),
                settings=serial.describe(used))

def read_uart(port,stop,ready,rows,parser,problem):
    channel=None
    try:
        from serial_win32 import Win32Serial
        channel=Win32Serial(port,921600,timeout_ms=50)
        ready.set()
        while not stop.is_set():
            rows.extend(parser.push(channel.read(512)))
    except Exception as ex:
        problem.append(type(ex).__name__+" "+str(getattr(ex,"winerror","")))
    finally:
        if channel is not None:channel.close()
        ready.set()

def summarize(rows,stats,trace,elapsed,detail,link):
    d=trace.get("data") or {}
    rate=trace["complete"]/elapsed
    warns=[]
    # The original, unmodified V9 "passed_transport" includes spatial and
    # locator gates. Never relabel CCL failure as a NIC or continuity fault.
    issues=trace["issues"]
    rx_issues=[q for q in issues if q in ("continuity","metadata","wire","stale","receive_under_29_5")]
    if trace["error"] or detail["recoveries"]:warns.append("接收器异常或过载恢复")
    if rx_issues or d.get("absent_ids",0):
        warns.append("未通过连续接收检查")
    if not trace["transport"]:warns.append("整链门禁未通过  "+", ".join(issues))
    if not link["confirmed"]:warns.append("未证实曝光与相位锁定")
    result=dict(samples=len(rows),qualified_chain=trace["transport"],issues=issues,
                rx_issues=rx_issues,wall_s=elapsed,wall_fps=rate,
                complete=trace["complete"],missing=d.get("absent_ids"),
                burst=detail,session=trace["session"],metric=False,link_verified=link["confirmed"],
                display_fps=None,warnings=warns)
    if not rows:
        warns.append("未收到新鲜完整帧")
        return result
    center=[statistics.median(v["mean_"+k]/192 for v in rows) for k in ("l","r")]
    saturated=[statistics.median(v["clip_"+k]/192 for v in rows) for k in ("l","r")]
    if min(center)<22.:warns.append("至少一眼中心亮度低，请补充漫射光")
    if max(saturated)>=.125:warns.append("高光溢出，请避开直射光")
    if stats["cc_errors"]:warns.append("存在无效定位帧，禁止输出目标坐标")
    if stats["zncc"]<1.:warns.append("精化覆盖低，请检查照明、纹理及标定")
    result.update(centers=center,clipped=saturated,coverage=stats["reliable"],
        refined=stats["zncc"],cc_errors=stats["cc_errors"],
        supported=statistics.median(v["overlay"] for v in rows),skew=d.get("vertical_sync_lines",{}).get("max"))
    return result

def show(r,joined):
    print(f'完整接收 {r["complete"]} 帧，墙钟 {r["wall_s"]:.2f} 秒，{r["wall_fps"]:.2f} FPS，首尾帧号之间缺 {r["missing"]} 帧')
    if r["samples"]:
        a,b=r["centers"]
        skew="未知" if r["skew"] is None else f'{r["skew"]:.3f}'
        print(f'中心亮度 L {a:.1f}  R {b:.1f}，可信 {r["coverage"]:.2f}%，精化标记 {r["refined"]:.2f}%，叠加支持 {r["supported"]:.2f}%')
        print(f'定位错误 {r["cc_errors"]}/{r["samples"]} 个抽样帧，最大行差 {skew}')
    if joined["confirmed"]:
        s=joined["settings"]
        print(f'COM9 与网口逐帧核对通过 {joined["checked"]} 帧，最后一次曝光 {s["last"]["exposure_lines"]} 行，增益码 {s["last"]["gain_code"]}')
        print(f'标签溢出 {s["flags"]["label_overflow"]}/{s["count"]} 个抽样帧')
    else:print("未取得完整的串口交叉证据",joined["errors"])
    for line in r["warnings"]:print("注意  "+line)
    print("以上仅为接收和成像诊断，未测屏幕刷新率。诊断网格禁止输出毫米值。")

def run(seconds,with_uart):
    need(6<=seconds<=120,"interval")
    cv2.setNumThreads(1)
    cfg=Profile()
    rx=LocalReceiver(cfg)
    parser=serial.Parser()
    rows,port_rows,problem=[],[],[]
    end_rx=threading.Event()
    end_uart=threading.Event()
    ready=threading.Event()
    worker=None
    th=None
    dest=ROOT/"board_test_kit/results_v10"/("health_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    need(dest.resolve()==dest,"output path")
    dest.mkdir(parents=True)
    print("诊断目录",dest.name,flush=True)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.settimeout(.045)
        d=new_run()
        log=Session(d,cfg,None,source="udp_headless")
        t0=None
        failure=""
        try:
            if with_uart:
                th=threading.Thread(target=read_uart,args=("COM9",end_uart,ready,port_rows,parser,problem),daemon=True)
                th.start()
                need(ready.wait(3),"COM9 open timeout")
            s.bind(("",SOURCE[1]))
            worker=threading.Thread(target=rx.run,args=(s,end_rx),daemon=True)
            t0=sample=time.perf_counter()
            worker.start()
            last=None
            while time.perf_counter()-t0<seconds:
                log.collect(rx)
                if rx.closed:raise RuntimeError(rx.failure or "receiver closed")
                now=time.perf_counter()
                _,batch,_,_=rx.read(now)
                if batch and now>=sample:
                    f=batch[-1]
                    if f["seconds"]!=last and 0<=now-f["seconds"]<.10:
                        last=f["seconds"]
                        sample=now+.18
                        row=derived(f)
                        row["overlay"]=round(float(100*np.mean(signed_support(f["disp_q"],f["conf"]))),4)
                        rows.append(row)
                end_rx.wait(.005)
        except BaseException as ex:
            failure=str(ex) or type(ex).__name__
            raise
        finally:
            end_rx.set()
            if worker is not None and worker.ident is not None:worker.join(2.)
            end=time.perf_counter()
            if th is not None:
                # The last committed frame's UART trailer can finish behind UDP.
                if not failure and not problem:end_uart.wait(.2)
                end_uart.set()
                th.join(2.)
                if th.is_alive():problem.append("UART thread timeout")
            if worker is not None and worker.is_alive():failure="receiver thread timeout"
            log.finish(rx,end,rx.failure or failure)
    if not log.rows:
        print("未收到完整的 OSC9 诊断帧。检查板卡供电、对应位流和直连千兆口。")
        safe=dict(error="no_complete_frames",session=d.name,serial=serial.describe(port_rows),
                  serial_error=problem,decoder=dict(rx.dec.counts),spool=rx.details(),metric=False)
        with (dest/"summary.json").open("x",encoding="utf8") as f:f.write(dump(safe)+"\n")
        return 2
    stream=audit(d.name)
    ids={(t["frame_id"],t["certificate"]["tick"],t["crc32"]) for t in log.rows}
    need(all((r["frame"],r["tick"],r["crc"]) in ids for r in rows),"unconfirmed frame")
    joined=compare(rows,port_rows,parser.counters)
    if problem:
        joined["confirmed"]=False
        joined["errors"]["COM9"]=problem
    stats=summary(rows)
    r=summarize(rows,stats,stream,end-t0,rx.details(),joined)
    show(r,joined)
    doc=dict(report=r,serial=serial.describe(port_rows),serial_counts=dict(parser.counters),
             matched=joined,samples=rows,stats=stats,receipt=stream,controller=digest(Path(__file__)),
             passive=True,parser=digest(Path(serial.__file__)),reader=signature())
    with (dest/"summary.json").open("x",encoding="utf8") as f:f.write(dump(doc)+"\n")
    return 2 if r["warnings"] else 0

def test():
    rows=[dict(frame=i,mean_l=9600,mean_r=11520,clip_l=2,clip_r=3,fg=23,loc_error=True,overlay=4.)
               for i in range(18)]
    def sample(i):
        return dict(kind="commit",pair=i,verified=True,vts_lock=True,decision=128,y_l=50.,y_r=60.,
                    saturated_l=2/192,saturated_r=3/192,fg_pixels=23,loc_errors=1,exposure_q4=352,
                    exposure_lines=22.,gain_code=16)
    ok=[sample(i) for i in range(len(rows))]
    need(compare(rows,ok,{})["confirmed"],"positive")
    need(not compare(rows,ok,dict(crc_error=1))["confirmed"],"bad CRC")
    need(not compare(rows,[],{})["confirmed"],"missing UART")
    need(not compare(rows,ok+ok[:2],{})["confirmed"],"duplicate")
    for k in ("verified","vts_lock","decision","loc_errors","fg_pixels","y_l","saturated_r"):
        data=[dict(t) for t in ok]
        data[5][k]=0
        need(not compare(rows,data,{})["confirmed"],"corrupt "+k)
    trace=dict(data=dict(absent_ids=0),transport=False,issues=["ccl_failure"],complete=210,error="",session="test")
    r=summarize(rows,dict(cc_errors=18,reliable=12.,zncc=.4),trace,7.,dict(recoveries=1),compare(rows,ok,{}))
    need(len(r["warnings"])==4 and not r["rx_issues"] and not r["qualified_chain"] and
         not r["metric"] and r["display_fps"] is None and r["wall_fps"]==30.,"classification")
    trace["issues"]=["wire"]
    trace["data"]["absent_ids"]=1
    cold=[dict(v,mean_l=128,clip_r=40) for v in rows]
    h=summarize(cold,dict(cc_errors=0,reliable=0.,zncc=5.),trace,7.,dict(recoveries=0),compare(cold,ok,{}))
    need(len(h["warnings"])==5 and h["rx_issues"]==["wire"] and not h["link_verified"],"darkness, glare, continuity, metadata")
    print("PASS exposure, ID, duplicate, CRC, lock, CCL, darkness and continuity gates")

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--seconds",type=int,default=15)
    ap.add_argument("--com9",action="store_true")
    ap.add_argument("--test",action="store_true")
    a=ap.parse_args()
    if a.test:test()
    else:sys.exit(run(a.seconds,a.com9))
