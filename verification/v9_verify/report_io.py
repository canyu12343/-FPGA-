"""Check a native VGA board build against the RTL actually simulated.
Checking never invokes PDS or the board, and never opens a dataset.
"""
from pathlib import Path
from report_paths import published
import argparse,csv,json,re,hashlib,zlib
ROOT=Path(__file__).resolve().parents[2]
SRC=ROOT/"hardware/pds_board_vga64/io_v9"
PIN=ROOT/"hardware/pds_board_vga64/io_v8/io_v8.fdc"
SIM=ROOT/".sim_out/v9"
OUT=ROOT/"verification/board_test_kit/results_v9/native_io"
MATRIX=("4_3100_63400_0","6_3100_63200_1","5_-3100_66500_0","5_0_142300_0","5_1200_350000_0",
        "7_-3000_64600_2","6_0_63200_3","5_3080_63200_4","4_-3160_66600_5")
RATE={"clk_27m":27.0,"cam1_pclk":56.0,"cam2_pclk":56.0,"pix74":74.25,"mac125":125.}

def need(x,msg):
    if not x:raise ValueError(msg)
    return x

def text(p):
    return p.read_text(encoding="utf-8-sig",errors="replace")

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def directory(name,kind):
    need(re.fullmatch(kind+r"_\d{8}_\d{6}_\d{3}",name),"unexpected directory name")
    p=(SIM/name).resolve(strict=True)
    need(p.parent==SIM.resolve(),"path outside simulation folder")
    return p

def files():
    src=[ROOT/n for n in text(SRC/"sources.txt").splitlines() if n.strip()]
    need(len(src)==16 and len({p.name for p in src})==16,"production file list")
    return src

def verify_files(path,ordered,other=()):
    items=list(csv.DictReader(text(path/"hashes.csv").splitlines()))
    seen={Path(x["Path"]).name:x["Hash"].lower() for x in items}
    need(len(items)==len(seen) and set(seen)=={f.name for f in (*ordered,*other)},"missing fixture "+path.name)
    for p in (*ordered,*other):
        value=sha(p)
        need(value==seen[p.name],"current source mismatch "+str(p))
        if p in ordered:need(value==sha(path/"src"/p.name),"snapshot mismatch "+str(p))
    return seen

def proof(chain,burst):
    d=directory(chain,"chain")
    s=directory(burst,"native")
    here=Path(__file__).parent
    rtl=[p for p in files() if p.name!="io_clocks_v8.v"]
    chain_files=verify_files(d,[*rtl,here/"tb_io_chain_v9.sv"],[ROOT/"verification/v8_verify/check_chain.py",ROOT/"software/host_pc/udp_cam_v8.py"])
    continuous=verify_files(s,[*rtl,here/"tb_native_stream_v9.sv",here/"sim_native_v9.cpp",here/"run_native_stream.ps1"])
    cl=text(d/"chain.log")
    need(text(d/"status.txt").strip()=="PASS" and "PASS native HDMI scan 1, checked 614400" in cl and
         "PASS paired DVP RGB565 to RGMII wire" in cl and "FATAL" not in cl and
         "PASS 614400 independent luminance bytes" in text(d/"pixels.log"),"wire-chain incomplete")
    raw=(d/"chain.bin").read_bytes()
    need(len(raw)==648000,"wire length")
    for i in range(480):
        pkt=raw[i*1350:(i+1)*1350]
        need(pkt[:8]==b"\x55"*7+b"\xd5" and zlib.crc32(pkt[8:-4])==int.from_bytes(pkt[-4:],"little"),"wire FCS")
        need(pkt[50:58]==b"OSV8\x00\x00\x00\x02" and int.from_bytes(pkt[58:60],"big")==i,"wire seq")
    need(text(s/"status.txt").strip()=="failed=0","stream failure")
    scores=[]
    for tag in MATRIX:
        log=text(s/(tag+".log"))
        need(log.count("PASS native VGA stereo")==1 and "FAIL" not in log,"invalid case "+tag)
        x={k:int(v) for k,v in re.findall(r"([a-z0-9_]+)=(-?\d+)",log)}
        need([x[k] for k in ("frames","skew","phase","mode")]==list(map(int,tag.split("_"))),"scenario mismatch")
        need(0<x["max_line_clocks"]<2700 and 0<x["fifo_peak"]<4096 and x["hdmi"]>=2 and x["mac_scan_clocks"]>0,
             "arbitration/preview "+tag)
        n=x["frames"]
        m=x["mode"]
        real=x["complete_udp"]
        if m==0 or m==4:
            need(real==(0 if m==4 else n) and x["lost"]==0 and x["hdmi"]>=2*n-1,"loss "+tag)
        if m==1:need(real==n-1 and x["lost"]==1,"poison isolation")
        if m==2:need(0<real<n,"lock recovery")
        if m==3:need(x["pattern"]>=1 and x["bars_pixels"]>921600,"hardware test mode")
        if m==5:need(real==n and x["blank"]>=5,"timeout test")
        scores.append(x)
    need({x["dline"] for x in scores if x["mode"]==0}>={-2,0,2},"skew coverage")
    need(sum(x["overlapping_writes"] for x in scores)>0,"no cross-generation test")
    logs=[d/name for name in ("chain.log","chain.bin","pixels.log","status.txt","hashes.csv")]
    logs.extend(s/name for name in ("status.txt","hashes.csv","verilate.log","compile.log",*(k+".log" for k in MATRIX)))
    return dict(chain=chain,stream=burst,scenarios=scores,chain_sources=chain_files,stream_sources=continuous,
                evidence={p.relative_to(SIM).as_posix():sha(p) for p in logs})

def timing(rtr,ror):
    clocks={}
    for row in re.finditer(r"^ *(\w+)\s+([\d.]+) MHz\s+([\d.]+) MHz\s+([\d.]+)\s+([\d.]+)\s+([-\d.]+)\s*$",rtr,re.M):
        name,target,freq,period,minimum,wns=row.groups()
        if name not in RATE:continue
        need(abs(float(target)-RATE[name])<.002 and abs(1000/float(period)-RATE[name])<.002,"clock period")
        clocks[name]=dict(fmax=float(freq),wns=float(wns),period=float(period),minimum=float(minimum),checks={})
    need(set(clocks)==set(RATE),"clock coverage")
    for corner in ("Slow","Fast"):
        for kind in ("Setup","Hold","Minimum Pulse Width"):
            label=f"{kind} Summary({corner} Corner):"
            block=rtr.split(label,1)[1].split("====",1)[0]
            for name in RATE:
                line=need(re.search(r"^ *"+name+rf"\s+(?:{name}\s+)?([+\d.-]+)\s+([+\d.-]+)\s+(\d+)\s+(\d+)\s*$",block,re.M),"missing "+name+label)
                w,t,v,total=line.groups()
                clocks[name]["checks"][corner+" "+kind]=dict(slack=float(w),total_slack=float(t),violations=int(v),endpoints=int(total))
    def count(tag,n):
        m=re.findall(r"^\|\s*\+?\s*"+re.escape(tag)+r"\s*\|\s*(\d+)\s*\|",ror,re.M)
        need(len(m)==n,"resource "+tag)
        return sum(map(int,m))
    resources=dict(lut=count("LUT",2),logic=count("LUT as Logic",2),lutm=count("LUT as Memory",1),ff=count("FF",2),
                   grid=count("DRM(grid)",1),apm=count("APM",1))
    good=True
    for name,x in clocks.items():
        need(abs(x["wns"]-x["checks"]["Slow Setup"]["slack"])<=.001,"corner consistency")
        good&=x["fmax"]>=RATE[name] and all(t["slack"]>=0 and t["violations"]==0 and t["total_slack"]==0 and
                                           t["endpoints"]>0 for t in x["checks"].values())
    return clocks,resources,good

def board(name):
    d=directory(name,"io")
    src=verify_files(d,[*files(),PIN,SRC/"sources.txt",SRC/"build.tcl",SRC/"build.ps1"])
    pads=re.findall(r"PAP_IO_LOC\} \{(\w+)\}",text(PIN))
    need(len(pads)==len(set(pads))==80,"pin conflicts")
    pnr=d/"prj_tasks/pnr_1"
    bit=pnr/"generate_bitstream/io_v9.sbit"
    fileset=[d/"build.log",d/"status.log",d/"hashes.csv",pnr/"report_timing/io_v9.rtr",pnr/"place_route/io_v9.ror",
             d/"prj_tasks/syn_1/synthesize/io_v9.snr",pnr/"place_route/ports_defalut_attribute.txt"]
    log,status,_,rtr,ror,snr,ports=map(text,fileset)
    seed=int(need(re.search(r"IO_V9_PLACE_SEED (\d+)",log),"seed")[1])
    need("seed="+str(seed) in status,"seed disagreement")
    clocks,util,met=timing(rtr,ror)
    drc=sorted(set(re.findall(r"^(?:E: [^:]+|C: DRC-\d+|W: Adm-40(?:88|96))",log,re.M)))
    unconstrained=sorted(set(re.findall(r"Timing-4086: Port '([^']+)'",log)))
    # DRC-2024 on the original open-drain I2C bus is separately documented.
    flags=[l for l in log.splitlines() if l.startswith("C: DRC-2024:")]
    allowed=all("i2c_master.v" in row and "sda_tri" in row for row in flags)
    gate=bool("IO_V9_COMPLETE" in log and "pass=True rc=0" in status and "All Constraints Met" in rtr and met and
              util["grid"]<=332 and util["lut"]<=119850 and util["apm"]<=518 and util["lutm"]==0 and
              "Adm-4096" not in snr and set(drc)<={"C: DRC-2024"} and allowed and
              bit.is_file() and bit.stat().st_size==9188552)
    return dict(project=name,seed=seed,clocks=clocks,resources=util,internal_pass=gate,source=src,
                image=bit.relative_to(ROOT).as_posix(),sha256=sha(bit) if bit.is_file() else None,
                drc=drc,unconstrained=unconstrained,pads=len(pads),
                evidence={p.relative_to(SIM).as_posix():sha(p) for p in fileset})
def artifacts(chain,stream,projects):
    p=proof(chain,stream)
    boards=[board(run) for run in projects]
    need(len({b["seed"] for b in boards})==len(boards),"repeated build seed")
    for b in boards:
        for f in files():
            if f.name!="io_clocks_v8.v":
                need(b["source"][f.name]==p["chain_sources"][f.name]==p["stream_sources"][f.name],"source mismatch")
    eligible=[b for b in boards if b["internal_pass"]]
    def margin(b):
        return min(clk["wns"] for clk in b["clocks"].values())
    choice=max(eligible,key=margin) if eligible else None
    return dict(bench_eligible=bool(choice),all_seeds_passed=bool(boards) and len(eligible)==len(boards),
                selected=choice["project"] if choice else None,bit=choice["image"] if choice else None,
                sha256=choice["sha256"] if choice else None,builds=boards,rtl=p,
                bench_tools={p.relative_to(ROOT).as_posix():sha(p) for p in
                    [Path(__file__),ROOT/"software/host_pc/status_io_v8.py",ROOT/"software/host_pc/udp_cam_v8.py",ROOT/"verification/v9_verify/bench.ps1"]})

def describe(v):
    def table(rows):
        return "\n".join("|"+"|".join(str(cell) for cell in r)+"|" for r in (rows[:1]+[["---"]*len(rows[0])]+rows[1:]))
    p=v["rtl"]
    status="内部证据通过，可进入台架" if v["bench_eligible"] else "仅仿真记录，暂不可下载"
    lines=["# V9 双目原分辨率预览与独立千兆发送",f"**{status}。** V9 仅含双目采集、同步、串口、HDMI 预览和以太网发送。深度核、三维计量、DDR3 与实际硬件接收不在本次位流验证范围。未做实体屏、物理层或相机实拍验收。",
           "在 1280×720 的 60 Hz 栅格中，左眼占 x=0–639，右眼占 x=640–1279，均位于 y=120–599。每眼 640×480、8 位灰度，相对 V8 的 160×120 放大显示，每眼独立图像样本增加 16 倍。仿真相机每秒提供 30 对图像。同一对可扫描两次。显示刷新次数与相机帧数分开统计。",
           "## 读写调度",
           "- UDP 帧沿用 OSV8 格式，每行双目交错，逐包 FCS。MAC 发送使能有效时独占读端口。HDMI 提前一行读取 640 对像素，两个行缓存交替。每行约有 2777.78 个 TX 周期，MAC 每 6000 周期最多占 1350 周期。端口和 HDMI 行存之间的三拍延迟随地址与有效位一起传递。",
           "- 正在显示的帧即使被新一帧接替，尚未取出的行仍受保护。每个摄像头使用单独的逐行请求和应答，允许写入已经被读走的行。4096 像素 FIFO 吸收相位差。短行停止进出队，坏帧不会发表。读超时、溢出会让串口 preview 健康位保持为 0 至复位。",
           "- 原图失效时撤下旧图，只有按下测试按键才显示色条。显示和读取行的请求有跨时钟应答。逻辑仿真只能验证协议顺序，不能验证物理亚稳态概率、同步器布线或外部器件裕量。",
           "## 按像素与包检查",
           f"独立 Icarus [双沿日志](../.sim_out/v9/{p['chain']}/chain.log)及[独立色彩转换检查](../.sim_out/v9/{p['chain']}/pixels.log)核对一幅完整双眼画面与同一对图的 480 个包。两路分别比对 614,400 个亮度值。",
           "连续仿真使用 27、125、74.25 MHz 和两路相位错开的 24 MHz 理想时钟，传感器输送可追溯帧号的 RGB565 测试图。外部锁定和链路可用状态由测试台控制。检查真实的帧配对、缓冲区、以太网字节与 FCS、显示时序及逐像素内容。统计区间含启动空画面，最后一次显示可不完整。"]
    series=[["场景","输入对","行差","实图包组","完整显示","丢帧计数","FIFO 峰值","行读取最长拍","跨代并发写采样数"]]
    for k,x in zip(MATRIX,p["scenarios"]):
        title=("连续","短行","丢锁恢复","按键模式","无网线","停帧")[x["mode"]]
        series.append([f"[{title}](../.sim_out/v9/{p['stream']}/{k}.log)",*[x[f] for f in ("frames","dline","complete_udp","hdmi","lost","fifo_peak","max_line_clocks","overlapping_writes")]])
    lines+=[table(series),
        "并发写采样数按 TX 观察写使能的周期计，不等于像素数。故障模式包含主动停发或跳过帧。按键切换测试图时的丢帧不可并入正常连续采集。无网线时仍由本地 TX 时钟驱动行读取。",
        "## PDS 2025.2 板级工程"]
    if v["builds"]:
        br=[["布局种子","27M","左 PCLK","右 PCLK","像素","MAC","最小保持 ns","物理 LUT","FF","DRM","APM","内部通过"]]
        for b in v["builds"]:
            c=b["clocks"];u=b["resources"]
            m=min(q["slack"] for clk in c.values() for k,q in clk["checks"].items() if "Hold" in k)
            br.append([f"[{b['seed']}](../.sim_out/v9/{b['project']}/prj_tasks/pnr_1/report_timing/io_v9.rtr)",*[f"{c[n]['fmax']:.3f}" for n in RATE],f"{m:.3f}",u["lut"],u["ff"],u["grid"],u["apm"],"是" if b["internal_pass"] else "否"])
        lines+=["频率列均为独立时钟的内部 Fmax，单位 MHz。逐个检查 Slow / Fast 的建立、保持和最小脉宽，所有时钟均须有有效端点。每份证据还检查 80 个管脚位置与仿真工程的源码一致性。",table(br)]
        if v["bench_eligible"]:
            lines+=[f"候选按五个时钟中最小的慢角建立裕量择优。位流 [io_v9.sbit](../{v['bit']})，SHA-256 为 `{v['sha256']}`。"]
        issues=sorted(set().union(*(set(b["unconstrained"]) for b in v["builds"])))
        lines+=["### 板外时序限制",
                "保留 V8 原 FDC，跨域时钟异步分组。Timing-4086 报出的输入为 "+"、".join(issues)+"。还需要实测相机相对 PCLK 的数据窗口、HDMI 接收端和 RGMII 的外部时序。I²C 的 DRC-2024 只放行原有 SDA 三态逻辑转换，需上板确认 ACK 和曝光回读。"]
    else:lines+=["尚未加入布局布线结果。"]
    lines+=["## 上板前",
            "复用 [V8 接线说明](OMNISTEREO_V8_BRINGUP.md)与 OSV8 接收端，使用本版独立脚本。Check 校验本地证据。Load 只写 SRAM，执行前请保证网口处在实验专线或未接网线。Status 与 Live 可在两个终端独立记录。拍摄前松开按键并等待锁定，画面故障或丢帧后重新采一组。",
            "~~~powershell\npwsh -NoProfile -File verification/v9_verify/bench.ps1 -Mode Check\npwsh -NoProfile -File verification/v9_verify/bench.ps1 -Mode Load -IsolatedCable\npwsh -NoProfile -File verification/v9_verify/bench.ps1 -Mode Status -Seconds 60\npwsh -NoProfile -File verification/v9_verify/bench.ps1 -Mode Live -Seconds 60 -Preview\n~~~",
            "采集与台架是不同环节。拍摄箱体时关闭 Live 接收器，参照[实拍交接单](OV5640_REAL_CAPTURE_NEXT.md)。原始 VGA 图包没有板端深度，不作为已上板 720p D96 的证据。"]
    return published("\n\n".join(lines)+"\n")

def run():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--chain")
    ap.add_argument("--stream")
    ap.add_argument("--build",action="append",default=[])
    ap.add_argument("--release",action="store_true")
    ap.add_argument("--check",action="store_true")
    a=ap.parse_args()
    if a.check:
        saved=json.loads(text(OUT/"board.json"))
        reviewed=saved["rtl"]
        current=artifacts(reviewed["chain"],reviewed["stream"],[r["project"] for r in saved["builds"]])
        need(current==saved and current["bench_eligible"],"evidence or board tools changed")
        print(saved["sha256"])
        return
    if not a.chain or not a.stream:ap.error("specify --chain and --stream")
    r=artifacts(a.chain,a.stream,a.build)
    OUT.mkdir(parents=True,exist_ok=True)
    if a.release:need(r["bench_eligible"],"no eligible routed candidate")
    body=json.dumps(r,indent=2,sort_keys=True)
    tag="board" if a.release else "report_"+a.stream+"_"+"_".join(a.build)
    out=OUT/(tag+".json")
    if out.is_file():need(out.read_bytes()==body.encode("utf8"),"earlier snapshot exists")
    else:
        with out.open("xb") as f:f.write(body.encode("utf8"))
    target=ROOT/("docs/V9_NATIVE_PREVIEW.md" if a.release or not (OUT/"board.json").exists() else "docs/V9_NATIVE_CANDIDATE.md")
    target.write_text(describe(r),encoding="utf8")
    print("Verified",len(MATRIX),"scenarios and",len(r["builds"]),"routed boards",out)
    for x in r["builds"]:print(x["seed"],x["internal_pass"],x["resources"],x["drc"],x["clocks"]["mac125"]["fmax"])

if __name__=="__main__":run()
