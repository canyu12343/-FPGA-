"""Rebuild the COM9 and host integration record without opening hardware."""
import argparse,binascii,hashlib,json,re,statistics,struct,sys
from pathlib import Path
from report_paths import published
import report_io as io
from report_io import ROOT,SIM,sha,need,text
sys.path.insert(0,str(ROOT/"software/host_pc"))
import com9_verify_v7 as legacy
from com9_verify_v9 import Audit
OUT=ROOT/"verification/board_test_kit/results_v9"
DOC=ROOT/"docs/V9_BOARD_INTEGRATION.md"
BOARD=ROOT/"hardware/pds_board_vga64/sync_v9"
REAL=ROOT/"board_test_kit/results_v7/board_20261219_1649/capture1.bin"
OLD=SIM/"tb_control_v9_20261220_141456_743735"
NEW=SIM/"tb_control_v9_20261220_141412_389900"
SWEEP=SIM/"tb_precision_v9_20261221_021221_663858"
WIRE=SIM/"tb_diag_uart_v9_20261221_021222_563502"
WIRE29=SIM/"tb_diag_uart_v9_20261221_021225_808968"
STATUS=SIM/"tb_status_osc9_v9_20261221_021241_468885"
DVP=SIM/"tb_dvp_checked_v9_20261220_142916_882563"
LOOP=[OUT/("loopback_depth_20261220_"+t+".json") for t in ("141635_766182","141645_301184")]


def link(p):
    return "../"+p.relative_to(ROOT).as_posix()


def fixture(folder):
    need(text(folder/"status.txt").strip()=="PASS","incomplete "+folder.name)
    rows=json.loads(text(folder/"hashes.json"))
    for rel,h in rows.items():
        p=ROOT/rel
        need(ROOT in p.resolve().parents and sha(p)==sha(folder/"src"/p.name)==h,"mismatch "+rel)
    result=text(folder/"run.log")
    need("PASS" in result and not re.search(r"FATAL|ERROR|FAIL",result),"fixture "+folder.name)
    return result


def history():
    need(sha(REAL)=="dfeae076ab09e1e5ae81ec6f2d01699aa4bc4dcb9beaa4b4ff720c02a9492561","historical capture")
    data=REAL.read_bytes()
    rows=[legacy.decode(data[k:k+58]) for k in range(0,len(data),58)]
    records=[json.loads(x) for x in text(REAL.with_suffix(".jsonl")).splitlines()]
    need(len(rows)==len(records)==775 and all(all(r[k]==v for k,v in s.items()) for s,r in zip(rows,records)),"V7 records")
    ae=[r for r in rows if r["ae_locked"] and not r["replay_done"]]
    need(ae[0]["pair_id"]==7 and ae[0]["dt_cyc"]==-198474,"initial phase")
    steps=[b["dt_cyc"]-a["dt_cyc"] for a,b in zip(ae,ae[1:]) if b["dt_cyc"]-a["dt_cyc"]>500]
    need(len(steps)==28 and all(7310<=s<=7316 for s in steps[:26]),"VTS response")
    need(4500<=steps[-2]<=4600 and 1826<=steps[-1]<=1830,"tail")
    lock=[r for r in ae if r["locked"]]
    ids=[r["pair_id"] for r in lock]
    need(ids[0]==127 and ids.count(421)==2 and 422 not in ids and ids[-1]==722,"V7 missing packet")
    need(sorted(set(i for i in ids if i>=423))==list(range(423,723)),"continuous tail")
    h=statistics.median((r["line_l"]+r["line_r"])/2 for r in lock)
    need(all(r["dt_cyc"] in (-1933,-1934) for r in lock),"V7 phase band")
    return statistics.median(steps[:26]),h,statistics.median(abs(r["dt_cyc"]) for r in lock)/h


def trace():
    for flag,d in enumerate((OLD,NEW)):
        log=fixture(d)
        need("PASS injected VTS mismatch flags=8 lock=0 ae=0" in log and "PASS true control path" in log,"SCCB containment")
        got=re.findall(r"PASS servo ticks=(-?\d+) final=(-?\d+) corrections=(\d+) pairs=(\d+) commands=(\d+) lock_streak=(\d+) ratio=2 fine="+str(flag),log)
        expected=[(267,3,3,19,6,7),(-2606,-2,28,127,56,7)] if flag else [(267,15,4,24,8,7),(-2606,-26,28,127,56,7)]
        need([tuple(map(int,m)) for m in got]==expected,"control response")
    sweep=fixture(SWEEP)
    need("trials=2462 verified_transactions=4748" in sweep and "both timeouts" in sweep,"sweep")
    for d,div,n in ((WIRE,3,305),(WIRE29,29,21)):
        need(f"DIV={div} 8N2 packets={n+8} pairs={n} completions=15" in fixture(d),"serial log")
        raw=(d/"packets.bin").read_bytes()
        need(len(raw)==58*(n+12),"serial size")
        audit=Audit()
        list(audit.feed(raw[:-232]))
        s=audit.summary()
        need(s["passed"]==(n>=300) and s["consecutive_locked"]==n and s["replays"]==15 and not s["errors"] and not s["bad"],"normal wire")
        list(audit.feed(raw[-232:]))
        need("tx_overflow" in audit.errors and not audit.summary()["passed"],"overflow")
    need("PASS 2 complete, 8 malformed, legacy accepted 4 malformed, 70 exact pixels" in fixture(DVP),"capture")
    need(not text(DVP/"elaborate.log").strip(),"top-level elaboration")
    need("PASS OSC9 report layout" in fixture(STATUS), "A5 39")
    packed=[s.strip() for s in text(STATUS/"src/contest_board_v9.v").splitlines()
            if s.strip().startswith(("assign led=","wire [159:0] report="))]
    need(len(packed)==2 and text(STATUS/"board_status.vh").splitlines()==packed,"status packing")
    groups=[(0x20,8,-198468,-110,65535,9),(0x38,0,88,0,0,9),
            (0xba,0,88,0,0,9),(0xce,0,88,0,0,10)]
    expected=bytearray()
    for k in range(12):
        led,err,*tail=groups[k//3]
        expected.extend(struct.pack("<HBBIihHI",0x39a5,led,err,(k-3)&0xffffffff,*tail))
    need(expected==(STATUS/"wire.bin").read_bytes(),"independent A5 39 bytes")


def loopbacks():
    for f,hz in zip(LOOP,(30,60)):
        r=json.loads(text(f))
        for p,h in r["sources"].items():
            need(sha(ROOT/p)==h,"UDP source "+p)
        n=2*hz
        need(r["passed"] and "no NIC or FPGA" in r["mode"] and r["count"]==n and r["frequency"]==hz,"test transport")
        need(r["sent"]["generated"]==r["recv_packets"]==1200*n and r["counters"]=={"complete":n},"loss")
        for key in ("arrivals","offscreen_draw"):
            need([e[0] for e in r[key]]==list(range(1,n+1)),key)
        observed=(n-1)/(r["arrivals"][-1][1]-r["arrivals"][0][1])
        need(abs(observed-r["arrival_fps"])<1e-5,"arrival rate")
        yield f"|[{hz} fps]({link(f)})|{r['recv_packets']:,}|{n}/{n}|{r['source_fps']:.3f}|{observed:.3f}|{statistics.median(e[1] for e in r['offscreen_draw']):.3f}|"



def report():
    step,h,residual=history()
    trace()
    t=["# V9 板级整合与同步验证","",
       "分开验收串口、原始双目视频和视差图。串口仅用于同步和冻结重放诊断，不能替代千兆网接收链。V9 没有新实拍或实屏结论。","",
       "|用途|输入与输出|现有证据|","|---|---|---|",
       "|COM9 诊断|VGA 两眼各 4×4 平均到 160×120，D32 Q6，只发 58 字节诊断|[独立同步顶层](../hardware/pds_board_vga64/sync_v9/dual_uart_sync_v9.v)，见下文|",
       "|OSV8 采图|UDP 52008 传双目 VGA 灰度，HDMI 720p60 双眼预览|[原始图像与种子结果](V9_NATIVE_PREVIEW.md)|",
       "|OSV9 深度|UDP 52009 传 VGA D96 Q6 和置信度，HDMI 由片上缓存扫描|[深度链验证](V9_DEPTH_PIPELINE.md)，无匹配标定时拒绝公制测量|",
       "|OSC9 整机|UDP 52010，COM9 可旁听 A5 39 状态|[整机操作页](V9_CONTEST_STATION.md)，不可混用 D603 或 OSV9|","",
       "## 真实历史轨迹与控制器","",
       f"重新解析 [V7 串口原件]({link(REAL)}) 的 775 个包，逐条核对 CRC 和 JSON 字段。首条 AE 锁定记录为第 7 对，左右相差 −198,474 拍，约 −7.351 ms。28 次大步进中，前 26 次中位变化 {step:.0f} 拍，约为实测 HREF 周期 {h:.0f} 拍的 4 倍。该模式的最大命令增量为 8，据此推断该 VGA 配置每两个 VTS 码约移动一个 HREF。其他传感器模式需要独立测定。","",
       f"第 127 对首次上锁，锁后约 {residual:.4f} 行，原整数 dline 掩盖了残差。记录出现两次 421 后直接到 423，故只把 423 至 722 计为末段连续 300 对。包记录不能单独确定丢失位置。旧顶层在 UART 忙时不保存 pair_valid，存在足以造成同类现象的独立缺陷。","",
       "新控制器以 H 为两眼实测行周期均值。连续 4 对绝对误差 ≤5H/16 才上锁，超过 7H/16 失锁。步长为 round(2×|dt|/H)，调整先到的相机，最大加 8，再恢复 984。两次写回均要求 SCCB 确认和读回。没有改变曝光或测量尺寸算法。","",
       "|缩比回路，H=24 拍|旧残差|新残差|旧/新修正次数|旧/新观测对数|","|---|---:|---:|---:|---:|",
       "|+267 拍起步|+15 拍|+3 拍|4 / 3|24 / 19|","|−2,606 拍起步|−26 拍|−2 拍|28 / 28|127 / 127|","",
       f"[旧回路]({link(OLD/'run.log')})、[新回路]({link(NEW/'run.log')}) 均含 SCCB 主机、双路初始化和在 VSYNC 延迟生效的传感器模型。负向大偏置残差幅度减小 92.31%，只属于这个模型。两组故意破坏 VTS 读回均返回 flags=8、AE 和同步锁撤销。[独立扫频]({link(SWEEP/'run.log')}) 覆盖 2,462 个偏差值、4,748 笔事务、超时、停帧和重锁。","",
       "## 诊断与冻结帧完整性","",
       f"- [采集验证]({link(DVP/'run.log')}) 发现旧存储只统计每组最后一行是否足宽。新增逐行字节和行数检查，原来误收的 4 个坏帧全部拦截。8 个坏帧均拒绝，2 个好帧共 70 个输出逐点等于 RGB565 灰度与 4×4 平均参考。错误信号先于完成翻转一拍稳定。",
       f"- [8N2 发送验证]({link(WIRE/'run.log')}) 从 UART 引脚采样 305 个连续配对事件和 15 个重放完成事件，包含计数回卷、同拍合并及队满同拍出入。另以真实分频 29 检查 [21 对与 15 次重放]({link(WIRE29/'run.log')})。两次故意超容量均产生粘滞错误。数据是测试向量，未代替真实冻结帧深度验证。",
       "- 旧固件仍用 D6 02。新同步固件独立使用 D6 03，保持 58 字节布局和 CRC16。diag[7] 为溢出，diag[6] 为配对事件，status[7] 为重放完成。心跳不计帧，接收端拒绝混用旧协议。",
       "- 下次实板验收应先启动接收并复位本固件。要求连续 300 对锁定、原始相差 ≤7H/16、计数无断档、同一冻结帧 15 次重放均 19,200 点且三条 CRC 不漂移。任何丢锁、读回失败、串口错包和溢出均判失败。此门槛尚未上板验证。","",
       "## OSC9 串口排障","",
       f"[仿真串口原始字节]({link(STATUS/'wire.bin')})取自整机状态打包表达式和实际发送模块，测试台提供状态输入。12 个包、240 个字节与独立构造的预期值相符。覆盖负行差、配对计数回卷、断网时有预览、放行和 HDMI 配置故障。状态包没有 CRC 和位流编号，不能用作链路、帧率或实物精度证明。","",
       "## 主机回环","",
       "|发包目标|接收包|完整及离屏绘制帧|实际发送 fps|实际接收 fps|离屏绘制中位 ms|","|---|---:|---:|---:|---:|---:|",
       *loopbacks(),"",
       "Windows 本机短时 UDP 回环复用三帧由 RTL 生成的线路数据，更新帧号。测试专用适配器绑定回环端口，正式接收器仍检查对端地址。各运行 2 秒，只能说明这台主机在测试时跟得上。未通过网卡、PHY、HDMI、真实摄像头，60 fps 项仅用于主机压力测试。",""]
    return t


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--check",action="store_true")
    a=parser.parse_args()
    lines=report()
    body=published("\n".join(lines))
    if a.check:need(text(DOC)==body,"stale board report")
    else:DOC.write_text(body,encoding="utf8")
    print("PASS 775 archived packets, both servo loops, capture and UART fences, two loopbacks")


if __name__=="__main__":main()
