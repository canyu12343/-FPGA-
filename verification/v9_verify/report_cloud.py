"""Check the cloud-worker exchange offline. Results must have been authenticated separately."""
import argparse,hashlib,json,os,re,zipfile
from pathlib import Path
from report_paths import published
from cloud_a3_exchange import pack,receive
from cloud_io_exchange import assemble
from compare_frames import BASE,ROOT,digest,frames,sources,require

OUT=ROOT/"verification/board_test_kit/results_v9"
DOT=OUT/"dot"
RET=DOT/"return"
SIM=ROOT/".sim_out/v9"
ART=ROOT/"docs/V9_DOT_RESULTS.md"
INITIAL="depth_20261220_130023_940"
CONTROL="A3_20261220_120744_378"
TRIALS={
 "5e7e0d1978c3":("A3_20261220_132305_293","八路缓存"),
 "04c021fed906":("A3_20261220_135528_534","四路缓存与分组亚像素，配对测速"),
 "c84aa1aae7e0":("A3_20261220_140715_223","八路缓存、分组亚像素、竖向两拍")}
def read(p):return json.loads(p.read_bytes())
def link(p):return "../"+p.relative_to(ROOT).as_posix()
def check_bytes(path,sha):
    require(path.is_file() and digest(path)==sha,"unexpected SHA-256 "+str(path))

def audit_io():
    original=RET/"swap27.json"
    check_bytes(original,"f53c82d90d6371324cec95575168d5041bf8ae00a94602e46685d4f27da6be4d")
    data=read(original)
    z=DOT/"PG200_Dot_cee1343464b1.zip"
    check_bytes(z,data["input_sha256"])
    with zipfile.ZipFile(z) as kit:
        content=kit.read("SHA256.json")
        rows=json.loads(content)
        require(data["verified"]=="Verified "+hashlib.sha256(content).hexdigest(),"archive contents")
        common=[k for k in rows if k.endswith((".v",".cpp",".sv"))]
        require(len(common)==44,"input count")
        for name in common:
            check_bytes(SIM/INITIAL/"src"/Path(name).name,rows[name])
    require(set(data["cases"])==set(("clean","short","lock","unplug")),"cases")
    for tag,c in data["cases"].items():
        body=c["run.log"]
        require(c["worker_exit_status"]!=0 and "FAIL frame accounting" in body,"failure missing")
        if tag!="short":
            require("44.51970 ms id=2" in body and "flags=04" in body,"fault phase")
    io=RET/"io_compare.json"
    check_bytes(io,"5da9927318e08fbb6b89051917da1f5c9979ace820a774c6cba492644d341ca1")
    raw,hashes=assemble()
    require((DOT/"PG200_IO_81931c8543a7.zip").read_bytes()==raw,"IO snapshot")
    obs=read(io)
    require(digest(Path(__file__).with_name("cloud_io_pair.py"))==obs["driver"],"boundary checker")
    for k,h in hashes.items():require(h==obs[k]["manifest"],"IO fixture changed")
    trace=obs["trace"]
    require(trace["exit"]!=0 and "ENV_MISMATCH req=1 link_req=1 init=1 ae=1 cam1=1 cam2=1 flip=1 init_err=1 vts=1 fault=0 link=1 allow=0 line_ok=1 dline=-2 ticks=1202002" in trace["run"]["clean"],"missing force failure")
    require(obs["ports"]["exit"]==0 and obs["os"]=="Linux","simulation failed")
    report=obs["ports"]["result"]
    require(report["host"]=="Linux" and report["requested"]=="all" and report["seed"]==27 and
            report["swap"] and report["synthetic"] and report["sha256"]==hashes["ports"],"scope")
    require(report["pattern"]=="6daedd667e0816cf62467800b8575d840ca6d1249ecc3b142c21c881b15a1823","image changed")
    require(len(report["cases"])==4,"missing cases")
    byframe={}
    for i,r in enumerate(report["cases"]):
        frames=[6,4,4,3][i]
        tag=("clean","short","lock","unplug")[i]
        commits=[m for m in range(1,frames+1) if not (i in (1,2) and m==2)]
        body=obs["ports"]["run"][tag]
        require(r["log"]==body and "PASS real RTL:" in body and "FAIL " not in body and "ENV_MISMATCH" not in body,"bench")
        require((r["frames"],r["mode"],r["committed"],r["dline"])==(frames,i,commits,[-2,2,0,2][i]),"counts")
        require(r["wire_frames"]==([] if i==3 else commits) and r["fcs"]==[7200,3844,3924,0][i]==sum(r["packets"].values()),"wire")
        require([m["frame"] for m in r["core"]]==commits,"core")
        for x in r["core"]:
            index=(x["frame"]-1)%3
            require(x["near"]==x["interior"]==39900 and x["target_q6"]==(7,29,66)[index]*64,"patch")
            require(byframe.setdefault(index,x["sha256"])==x["sha256"],"different output after recovery")
    require(len(set(byframe.values()))==3,"repeated image")
    return original,io,report

def local_timing():
    d=OUT/CONTROL
    binary=SIM/CONTROL/"veril_swap1_II1/sim_swap1_II1.exe"
    params=d/"swap1_II1_params.txt"
    end=d/"status.txt"
    build=binary.stat().st_mtime-params.stat().st_mtime
    sim=end.stat().st_mtime-binary.stat().st_mtime
    require(0<build<1000 and 0<sim<3000,"timestamp range")
    return build,sim

def write(check,final):
    before,after,controls=audit_io()
    results=[]
    for h,(key,title) in TRIALS.items():
        file=RET/(h+".json")
        receipt=OUT/key/"dot_receipt.json"
        if not receipt.exists():
            if final:raise ValueError("missing receipt "+key)
            continue
        hashes=read(receipt)
        receive(key,hashes["result_sha256"],False)
        require(hashes["manifest"].startswith(h) and digest(file)==hashes["result_sha256"],"receipt")
        require(frames(OUT/key)==(frames(BASE)[0],read(file)["run_sha256"]),"changed replay")
        results.append((h,key,title,file,read(file)))
    a=SIM/INITIAL
    duration=(a/"run.exe").stat().st_mtime-(a/"hashes.csv").stat().st_mtime
    require(60.3<duration<60.6,"changed local time")
    t=["# Dot 回传核验与主机速度比较","",
       "仅比较软件工具的耗时。云端 Linux 使用 Verilator 5.032、G++ 14.2、Make 4.4.1，构建并发 2。本机 Windows 使用 Verilator 5.055 开发版和 MinGW G++ 8.1，原脚本串行编译。未在云端运行 PDS。","",
       "## 720p D96 Q6 生产向量","",
       "|版本与返回原件|编译秒|仿真秒|合计秒|核验|","|---|---:|---:|---:|---|"]
    for h,key,title,p,r in results:
        t.append(f"|[{title}]({link(p)})|{r['build_s']:.3f}|{r['simulation_s']:.3f}|{r['build_s']+r['simulation_s']:.3f}|30 / 30|")
    t+=["","返回日志逐帧比对 [V8 本机参考]("+link(BASE/"swap1_II1_run.log")+")。每帧 921,600 个像素、942,167 拍，核对全部计数器与输出 CRC32。不向云端提供参考输出。帧 CRC 相同不能证明所有输入逐像素等价。",""]
    for h,key,title,p,r in results:
        if h!="04c021fed906":continue
        local=OUT/CONTROL
        m=sources(local/"hashes.csv")
        require(m==sources(OUT/key/"hashes.csv") and len(m)==27,"different comparison inputs")
        require((local/"swap1_II1_params.txt").read_text().splitlines()==r["params"],"different params")
        require(frames(local)[0]==frames(OUT/key)[0],"replay mismatch")
        b,s=local_timing()
        cb,cs=r["build_s"],r["simulation_s"]
        t+=["## 同一组 30 帧的耗时","",
            f"[本地快照]({link(local/'hashes.csv')}) 与[云端输入快照]({link(OUT/key/'hashes.csv')}) 的 27 项指纹和编译参数一致。辅助模块在两边都拼入同一编译单元。本地编译、运行耗时分别按参数文件写完至 EXE 链接完成、EXE 链接完成至作业写出状态估算。不能用首条仿真输出代替起始时刻。云端使用单调时钟，两边均不含传包和等待时间。","",
            "|执行位置|构建秒|仿真秒|合计秒|","|---|---:|---:|---:|",
            f"|Windows 本地|{b:.2f}|{s:.2f}|{b+s:.2f}|",f"|Dot Linux|{cb:.2f}|{cs:.2f}|{cb+cs:.2f}|","",
            f"云端构建提速约 {b/cb:.2f} 倍。相对于本地，云端仿真耗时变化 {(cs/s-1)*100:+.1f}%，合计耗时变化 {((cs+cb)/(s+b)-1)*100:+.1f}%。这是两套实际工具链各一次的结果，编译器、优化级别、后台负载和机器均有差异。适合把独立回归与本地布局布线并行执行。",""]
    t+=["## VGA 深度板仿真","",
       f"第一次 VGA 回归的 42 个 RTL 加两个测试文件逐个比过哈希。本机构建约 {duration:.2f} 秒，Dot 阶段消息回报 16.228 秒，约 {duration/16.228:.2f} 倍。云端更换了眼序、合成场景和帧数，这个对比只用于了解构建开销。","",
       f"- [第一轮未通过的原始日志]({link(before)}) 包含四个失败，保留原样。三个工况在 44.51970 ms 取消，短行在此之前已被正常拦截。",
       f"- [观测版和显式驱动版]({link(after)}) 在同一 Verilator 上隔离控制信号。原测试台强制给定无初始化错误，第 1,202,002 拍实际读到 init_err=1、allow=0，摄像头 1 NACK 位不符合测试台合同。没有通过屏蔽生产错误标志来放行。",
       "- 显式驱动只在仿真中代替 OV5640 初始化器、VTS 同步控制器和 PHY 管理模块。板级顶层、读图与传输通路、输入生成器、全部 C++ 检查和 Python 门槛不变。不能据此验收物理 SCCB、PHY、网络或 HDMI。","",
       "|工况|输入|内部提交|线路完整帧|FCS 包数|左、右、网口峰值|","|---|---:|---:|---:|---:|---|"]
    for title,x in zip(("正常","短一字节","失锁","断网"),controls["cases"]):
        t.append(f"|{title}|{x['frames']}|{len(x['committed'])}|{len(x['wire_frames'])}|{x['fcs']}|{' / '.join(map(str,x['fifo']))}|")
    t+=["","云端共检查 14,968 包，17 对输入中内部提交 15 对、网络完整输出 12 对。三种合成位移 7、29、66 px 的内部区域各 39,900 点均在 ±1 px 内，未把这项结果外推为实物计量精度。返回的是日志、校验值和统计，原始网络二进制留在云端，未在本机重复执行同组仿真。","",
        "~~~powershell","python -s -B -X utf8 verification/v9_verify/report_cloud.py --check","~~~",""]
    text=published("\n".join(t))
    if check:require(ART.read_text(encoding="utf8")==text,"report changed")
    else:ART.write_text(text,encoding="utf8")
    print("Verified",len(results),"A3 trials and four paired IO tests")
if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--check",action="store_true")
    p.add_argument("--final",action="store_true")
    a=p.parse_args()
    write(a.check,a.final)

