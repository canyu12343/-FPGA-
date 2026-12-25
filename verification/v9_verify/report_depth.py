"""Check recorded VGA depth evidence offline. No camera, IP socket, simulation or PDS access."""
import argparse,csv,json,re,sys
from pathlib import Path
from report_paths import published
import report_io as io
from dot_worker import evidence,require,sha,table
from check_depth_wire import check
ROOT=io.ROOT
V9=ROOT/"verification/board_test_kit/results_v9"
SIM=io.SIM
SRC=ROOT/"hardware/pds_board_vga64/depth_v9"
CAP=V9/"depth_proof_20261220_130826_941533.json"
SPEED=[V9/n for n in ("throughput_depth_20261220_131604_795980.json","throughput_depth_20261220_131704_427253.json")]
UNITS=["tb_depth_queue_v9_20261220_124729_048424","tb_camera_lines_v9_20261220_125342_068567"]
CASES=["3_3100_0","4_-3100_1","4_134_2","3_-2900_3"]
TITLE=["连续输入","左眼少一个字节","曝光或同步锁丢失","网线断开"]
def read(p):return json.loads(io.text(p))
def rel(p):return p.relative_to(ROOT).as_posix()
def link(p):return "../"+rel(p)
def saved(d):
    records=list(csv.DictReader(io.text(d/"hashes.csv").splitlines()))
    out={Path(r["Path"]).name:r["Hash"].lower() for r in records}
    require(len(out)==len(records),"duplicate source names")
    for k,h in out.items():require(sha(d/"src"/k)==h,"snapshot changed "+k)
    return out
def review():
    v=read(CAP)
    d=io.directory(v["simulation"],"depth")
    for k,h in v["tools"].items():require(sha(ROOT/k)==h,"checker changed "+k)
    for k,h in v["hashes"].items():require(sha(d/k)==h,"evidence changed "+k)
    require(saved(d)==v["sources"],"source manifest")
    profile=read(d/"src/depth_profile.json")
    require(profile==v["profile"] and profile["mode"]=="diagnostic_identity" and profile["wire_id"]==0 and
            profile["camera"] is None and not profile["swap"] and profile["params"]["BUF_ROWS"]==16,"wrong fixture")
    head,rom=table(False)
    require(io.text(d/"src/grid_boot.hex")==rom and
            io.text(d/"src/depth_profile.vh").splitlines()[:-1]==head.splitlines()[:-1],"boot bytes")
    require(len(v["golden"])==3 and len(v["tests"])==4,"missing trials")
    for g in v["golden"].values():
        for field in ("q","conf"):
            b=g[field]
            require(b["samples"]==307200 and b["expected"]==b["observed"] and b["mismatches"]==0,"golden difference")
    for case,expected in zip(CASES,v["tests"]):
        current=evidence(d/case,*map(int,case.split("_")),False)
        info=expected.copy()
        dec=info.pop("decoder")
        require(json.loads(json.dumps(current))==info,"packet evidence")
        require(dec.get("complete",0)==len(info["wire_frames"]) and dec.get("incomplete",0)==int(info["mode"] in (1,2)),"host receiver")
        for r in info["core"]:
            require(r["sha256"]==v["golden"][str((r["frame"]-1)%3)]["frame_hash"],"not identical after recovery")
    for folder in UNITS:
        test=SIM/folder
        require(io.text(test/"status.txt").strip()=="PASS" and "PASS" in io.text(test/"run.log"),"unit failure")
        for s,h in read(test/"hashes.json").items():
            require(sha(ROOT/s)==sha(test/"src"/Path(s).name)==h,"changed unit "+s)
    check(SIM/UNITS[0]/"blocks.bin")
    paths=[ROOT/n for n in io.text(SRC/"sources.txt").splitlines()]
    require(len(paths)==43,"source list")
    for p in paths:
        if p.name=="io_clocks_v8.v":require(sha(p)==read(io.OUT/"board.json")["builds"][0]["source"][p.name],"different PLL")
        else:require(sha(p)==v["sources"][p.name],"different RTL "+str(p))
    perf=[]
    for k,s in enumerate(SPEED):
        obj=read(s)
        require(len(obj["samples"])==30,"timing trials")
        if k:
            for n,h in obj["hashes"].items():require(sha(ROOT/n)==h,"host performance source changed "+n)
        for label,values in zip(("decode_ms","render_ms","combined_ms"),(*zip(*obj["samples"]),[sum(r) for r in obj["samples"]])):
            import statistics
            t=obj["stats"][label]
            require(t["p50"]==statistics.median(values) and t["p95"]==sorted(values)[28],"timing calculation")
        perf.append(obj["stats"])
    return v,d,paths,perf

def evaluate(name,sim,paths):
    d=io.directory(name,"depth_pds")
    src=saved(d)
    for f in paths+[io.PIN,SRC/"build.ps1",SRC/"build.tcl",SRC/"sources.txt"]:
        require(src[f.name]==sha(f),"routed RTL changed "+f.name)
    pads=re.findall(r"PAP_IO_LOC\} \{(\w+)\}",io.text(io.PIN))
    require(len(pads)==len(set(pads))==80,"pin map")
    for key in ("depth_profile.json","grid_boot.hex","build_depth_profile.py","calibration_pack_v9.py","calib_and_lut.py"):
        require(src[key]==sha(sim/"src"/key),"route vs simulation "+key)
    def header(x):
        lines=io.text(x/"src/depth_profile.vh").splitlines()
        require((x/"src/grid_boot.hex").resolve().as_posix() in lines[-1],"ROM source")
        return lines[:-1]
    require(header(d)==header(sim),"parameter divergence")
    log=io.text(d/"build.log")
    status=io.text(d/"status.log")
    seeds=re.findall(r"^DEPTH_V9_PLACE_SEED (\d+)\s*$",log,re.M)
    require(len(seeds)==1,"missing or ambiguous placement seed")
    seed=int(seeds[0])
    require(re.findall(r"\bseed=(\d+)\b",status)==[str(seed)],"seed mismatch")
    p=d/"prj_tasks/pnr_1"
    bit=p/"generate_bitstream/depth_board_v9.sbit"
    files=[d/"build.log",d/"build.err",d/"status.log",d/"hashes.csv",
         d/"prj_tasks/syn_1/synthesize/depth_board_v9.snr",p/"report_timing/depth_board_v9.rtr",
         p/"place_route/depth_board_v9.ror",p/"place_route/ports_defalut_attribute.txt"]
    snr,rtr,ror=map(io.text,files[4:7])
    clocks,util,met=io.timing(rtr,ror)
    flags=sorted(set(re.findall(r"^(?:E: [^:]+|C: DRC-\d+|W: Adm-40(?:88|96))",log,re.M)))
    warning=sorted(set(re.findall(r"Timing-4086: Port '([^']+)'",log)))
    allowed=all("i2c_master.v" in line and "sda_tri" in line for line in log.splitlines() if line.startswith("C: DRC-2024:"))
    ok=bool(bit.is_file() and bit.stat().st_size==9188552 and met and "pass=True rc=0" in status and
            "All Constraints Met" in rtr and "DEPTH_V9_COMPLETE" in log and set(flags)<={"C: DRC-2024"} and allowed and
            "Adm-4096" not in snr and util["grid"]<=332 and util["lut"]<=119850 and util["lutm"]==0 and
            363<=util["apm"]<=518 and "E:" not in io.text(d/"build.err"))
    return dict(project=name,seed=seed,meets=ok,flags=flags,warnings=warning,clocks=clocks,resources=util,
         bit=rel(bit) if bit.is_file() else None,sha256=sha(bit) if bit.is_file() else None,
         evidence={rel(p):sha(p) for p in files})

def write(builds,check_only=False):
    v,d,paths,perf=review()
    boards=[evaluate(x,d,paths) for x in builds]
    require(len({x["seed"] for x in boards})==len(boards),"duplicate seeds")
    t=["# PG200 板端 VGA 深度工程与 OSV9 接收器",
       "","**当前验证范围为离线数字电路。未连接真机、物理网线或外部显示屏验收。** 本工程的输入网格是恒等映射，外发标定号为零。上位机在此配置下禁用毫米数值与三维点云。下周拍摄请使用另一套[原图采集固件](V9_NATIVE_PREVIEW.md)。","",
       "## 标准输入与输出","",
       "- 两路 PCLK 各自采 RGB565。每眼有 16 个独立行槽，写完才提交。同一时间戳描述符要通过行序、帧序、双目行差、读出状态和锁定检查。坏行马上通知另一侧回收，避免拖累下一帧。末行必须等到下次 VSYNC 完成计数后才能通过。",
       "- 27 MHz 主时钟执行光学校正、严格 7×7 AD-Census、五路径 SGM、Q6 亚像素和三候选 11×11 ZNCC。整表 CRC32 校验通过后才准入。VGA 单眼每秒 9,216,000 个有效像素，空白期计入刺激。片内行缓存代替整帧 DDR。不能据此推断 720p 或 DDR3 已通过。",
       "- 125 MHz 网口每包 256 个像素，每像素 5 字节，依次为左灰度、右灰度、视差低字节、高字节、置信位。只发经过片上校正的原始精化结果，0xffff 保留为无效。1200 包共 1,536,000 字节图像数据，30 对每秒含前导码、FCS 和最小帧间隔约 396.86 Mbit/s。直连源 192.168.77.2，UDP 52009，目标为广播。",
       "- 最后一包携带整帧 CRC32，仅在左右尾标、深度核完成、帧号与校正描述符都一致时释放。中间包可以先到。接收器要求完整覆盖 1,200 个索引并核对整帧 CRC。丢包、冲突、超时、标定号不符或新帧跳号都会中断静态序列。CRC 用于检测传输差错，无身份认证功能。",
       "- HDMI 采用 1280×720 的 60 Hz 时序。每侧独立采样 320×240 并放大两倍，左边为校正灰度，右边为着色视差。三缓冲只在垂直空白交换。长时间停帧回到色条，不把旧图标记为实时。断开网线时不影响显示。HDMI 的颜色刻度与 PC 独立，定量依据只有 Q6 字段。",
       "","## 回归证据","",
       f"[独立检查记录]({link(CAP)}) 覆盖 3 组来自开发集渲染器的 VGA 灰度双目图。测试台经过 RGB565 模拟 DVP，采用 27 / 24 / 24 / 74.25 / 125 MHz 五个时钟和异步相位，驱动 10 包校正表。仿真代替了 PLL、物理 DDR 输出单元和外设就绪信号。PCLK 行周期测量、配对、校正、立体核与发包均使用真实 RTL。每对 307,200 个像素，共 921,600 个位置的 Q6 及置信字节与定点 Python 参考逐项一致。不同故障场景重复相同图像时另行核对哈希。",
       "","|工况|输入对|行差|有效提交|电脑完整帧|不完整包数|FCS 检查包数|完整屏扫描|行缓存峰值 左 / 右|网口块峰值|",
       "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for case,label,x in zip(CASES,TITLE,v["tests"]):
        a,b,c=x["fifo"]
        short=sum(n for n in x["packets"].values() if n<1200)
        t.append(f"|[{label}]({link(d/case/'run.log')})|{x['frames']}|{x['dline']:+}|{len(x['committed'])}|{len(x['wire_frames'])}|{short}|{x['fcs']}|{x['hdmi']}|{a} / {b}|{c}|")
    t+=["","两次故障都只拒绝第 2 帧，后续帧与相同输入的独立参考一致。模拟拔线时整帧仍在 FPGA 内部提交，没有字节发到网口。总共核验 11,368 个以太网包的 FCS。9 个可重组帧的全部载荷与深度核逐字节对照。残缺帧只发送了前缀，未计为测量。",
        "",f"[行缓存短测]({link(SIM/UNITS[1]/'run.log')}) 含异步时钟、短行、多行、少行、停顿、溢出与行差超限。6 对正常帧提交、6 对异常帧拒收。[发包短测]({link(SIM/UNITS[0]/'run.log')}) 另测帧号回绕、重排、校验与错误注入。",
        "","## 布局布线",""]
    if boards:
        t+=["|种子|27 MHz 核 Fmax|125 MHz MAC Fmax|74.25 MHz 显示 Fmax|物理 LUT|FF|DRM 网格|APM|LUTM|内部门禁|","|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|"]
        for b in boards:
            c=b["clocks"];u=b["resources"]
            f=V9/("route_"+b["project"]+".json")
            if f.exists():require(read(f)==b,"routed evidence changed")
            elif check_only:raise ValueError("missing record")
            else:
                with f.open("x") as out:json.dump(b,out,indent=2)
            t.append(f"|[{b['seed']}]({link(f)})|{c['clk_27m']['fmax']}|{c['mac125']['fmax']}|{c['pix74']['fmax']}|{u['lut']}|{u['ff']}|{u['grid']}|{u['apm']}|{u['lutm']}|{'通过' if b['meets'] else '未过'}|")
        t+=["","门禁检查五个内部时钟在 Slow、Fast 的建立、保持与最小脉宽，要求 80 个管脚、与仿真一致的 RTL 和网格。物理 LUT 不超过 119,850，DRM 网格不超过 332，APM 不超过 518，LUTM 为 0。真实 PCLK、HDMI、RGMII 板外相位、SCCB 开漏读写和相机曝光行差另验。"]
    else:t+=["当前报告尚未纳入独立深度板级工程的布局布线。原图采集和 720p 运算核的时序数据不适用于本工程。"]
    t+=["","## 上位机","",
        "OSV9 专用界面直接显示硬件输出。R 切换右眼或视差。带实测标定时，M 查看当前帧的点云，F 对连续八帧做运动检查与视差域中值融合。至少六票支持且末帧一致，不以早期帧填补末帧空洞。PC 不重算视差。几何求解器只能显示通过限制的实验读数，量产验收仍待实拍。出现错误、超时、断帧时清除旧结果。",
        "","|离线回放|解包 P50 ms|离屏绘制 P50 ms|合计 P50 ms|合计 P95 ms|","|---|---:|---:|---:|---:|"]
    for name,x,s in zip(("初版","查表着色与高精度时钟"),perf,SPEED):
        t.append(f"|[{name}]({link(s)})|{x['decode_ms']['p50']:.2f}|{x['render_ms']['p50']:.2f}|{x['combined_ms']['p50']:.2f}|{x['combined_ms']['p95']:.2f}|")
    t+=["","每次先预热三帧，再测三张原图循环 30 次的内存回放。电脑同时有其他工作，不能把全部差异归于某一条修改。不含网卡中断、内核排队、套接字收包、实际屏幕刷新或三维求解。单次试验出现 Windows 毫秒时钟量化导致的同时间戳，已换用高分辨率单调时钟，保持断帧与运动拒测。",
        "","~~~powershell","python -s -B -X utf8 verification/v9_verify/report_depth.py --check"+"".join(" --build "+n for n in builds),
        "python -s -B -X utf8 verification/v9_verify/test_workstation_depth.py",
        "python -s -B -X utf8 software/host_pc/workstation_depth_v9.py --headless --seconds 30",
        "python -s -B -X utf8 software/host_pc/workstation_depth_v9.py","~~~",
        "","前两条只查离线证据。后两条分别用于深度固件上板后的无界面记录和双窗口显示，二选一。使用真实校正网格时，需同时给出 --profile、--calibration 和 --audit。程序重新计算标定号并核对眼序、网格与原始标定文件。仅有恒等网格的固件不能使用该功能。"]
    f=ROOT/"docs/V9_DEPTH_PIPELINE.md"
    full=published("\n".join(t)+"\n")
    if check_only:require(io.text(f)==full,"report changed")
    else:f.write_text(full,encoding="utf-8")
    print("PASS",f,len(boards),"builds")

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--build",action="append",default=[])
    p.add_argument("--check",action="store_true")
    a=p.parse_args()
    write(a.build,a.check)
