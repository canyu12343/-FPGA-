"""Regenerate the engineering record only from immutable stage snapshots and PnR logs.
No simulations, dataset evaluations or PDS commands.
"""
import argparse,csv,json,os,re
from datetime import datetime
from pathlib import Path
from report_paths import published
import timing
from compare_frames import compare,sources
ROOT=timing.ROOT
OUT=ROOT/"verification/board_test_kit/results_v9"
SIM=ROOT/".sim_out/pds_v9"
ART=ROOT/"docs/V9_SILICON_EVIDENCE.md"
GRID=OUT/"grid_20261220_110350_259917"
MAP=OUT/"remap_20261220_104219_673413"
PACK=OUT/"calibration_packs/b3_160_guard"
CURVE=OUT/"curve_20261220_120656_043"
OCT=ROOT/".sim_out/v9/oct8_20261220_132216_379"
VERT=ROOT/".sim_out/v9/vertical_20261220_135132_726"


def check_vertical():
    with (VERT/"inputs.csv").open(encoding="utf-8-sig") as f:
        rows=list(csv.DictReader(f))
    assert len(rows)==3
    for row in rows:
        p=Path(row["Path"]).resolve(strict=True)
        assert ROOT in p.parents and row["Algorithm"]=="SHA256"
        assert timing.sha(p)==timing.sha(VERT/"src"/p.name)==row["Hash"].lower()
    assert (VERT/"status.txt").read_text().strip()=="PASS"
    data=(VERT/"test.log").read_text()+(VERT/"test.err").read_text()
    assert re.findall(r"PASS sgm_vertical_v9 tokens=\s*(\d+) boundaries=\s*(\d+) pauses=\s*(\d+)",data)==[("3291","146","801")]
    assert not re.search("FATAL|ERROR|FAIL",data)


def check_octet():
    for kind,folder,count in (("inputs",ROOT,5),("sources",OCT/"src",3)):
        with (OCT/(kind+".csv")).open(encoding="utf-8-sig") as f:
            rows=list(csv.DictReader(f))
        assert len({r["Path"] for r in rows})==len(rows)==count
        for row in rows:
            f=Path(row["Path"]).resolve(strict=True)
            assert folder in f.parents and row["Algorithm"]=="SHA256" and timing.sha(f)==row["Hash"].lower()
    assert (OCT/"status.txt").read_text().strip()=="PASS"
    data=(OCT/"test.log").read_text()+(OCT/"test.err").read_text()
    assert re.findall(r"PASS V9 cached octet and all lanes, cycles=(\d+) accepted=\s*(\d+)",data)==[("16384","13175")]
    assert not re.search("FATAL|ERROR|FAIL",data)


def core_choices(timings):
    import collections
    # A lower period or different fanout is never pooled into a clock claim.
    groups=collections.defaultdict(dict)
    for path,tag,obj in timings:
        p=Path(obj["project"])
        if p.parent!=SIM:continue
        strategy=(p/"strategy.txt").read_text(encoding="utf-8-sig")
        guide=re.search(r"fanout_guide=(\d+)",strategy)[1]
        key=(tag,guide,obj["period_ns"])
        seed=obj["seed"]
        assert seed not in groups[key],("duplicate in seed matrix",key,seed)
        groups[key][seed]=obj
    t=["","## 同一实现的种子对照","",
       "只统计同一时钟约束、同一扇出设置下的种子 1、2、3。缺测不能算通过。保留最慢频率，不用平均值掩盖失败。","",
       "|实现|扇出目标|约束 ns|种子 1 MHz|种子 2 MHz|种子 3 MHz|已过 / 计划|","|---|---:|---:|---:|---:|---:|---:|"]
    for (tag,guide,period),items in groups.items():
        values=["—" if i not in items else "%.4f%s"%(items[i]["fmax_mhz"],"" if items[i]["passed"] else " ×") for i in (1,2,3)]
        t.append("|%s|%s|%.3f|%s|%d / 3|"%(tag,guide,period,"|".join(values),sum(i in items and items[i]["passed"] for i in (1,2,3))))
    bad=SIM/"20261220_110807_311"
    rtr,=bad.glob("*_s3_9p500ns/prj_tasks/pnr_1/report_timing/v6_top_inst.rtr")
    first=timing.read(rtr).split("Startpoint  :")[1]
    assert "u_fb_bwd" in first and "groups[11].cached[3]" in first and "groups[10].cached[5]" in first
    assert re.search(r"net \(fanout=1\)\s+2\.540",first) and re.search(r"net \(fanout=32\)\s+2\.832",first)
    t+=["",f"[9.5 ns 四路版本种子 3 的第一条慢角路径]({link(rtr)}) 从反向反馈组 11 的局部最小值到组 10 的缓存。两段网络延迟分别为 2.540 和 2.832 ns，合计 5.372 ns，后段扇出 32。该次有 8,914 个建立时间违例点。只改变时钟目标不能保证布线稳定。",
        "",f"[八路反馈局部验证]({link(OCT/'test.log')}) 对 96 个视差和 12 个组最小值逐拍检查 16,384 拍，接纳 13,175 拍。保持每组独立的 P2，把末级六选一改为三选一，同时增加前级比较。局部验证不能替代 30 帧回放及多种子时序。"]
    t.extend(["",f"[竖向分段验证]({link(VERT/'test.log')}) U、UL、UR 三路的 P2 候选计算提前一拍，在现有寄存级重新分配组合逻辑。核对 3,291 个输入、146 个边界和 801 次停顿。只在表中明确标出竖向分段的构建启用。"])
    return t


def link(p):
    return os.path.relpath(p,ART.parent).replace(chr(92),"/")


def read(p):return json.loads(p.read_text(encoding="utf-8-sig"))


def curve_checks():
    with (CURVE/"sources.csv").open(encoding="utf-8-sig") as f:
        files=list(csv.DictReader(f))
    assert {Path(x["Path"]) for x in files}=={ROOT/"hardware/fpga_core/sgm_local_curve_v9.v",ROOT/"verification/v9_verify/tb_local_curve_v9.sv"}
    for x in files:assert x["Algorithm"]=="SHA256" and x["Hash"].lower()==timing.sha(Path(x["Path"]))
    log=(CURVE/"test.log").read_text(encoding="utf-8-sig")
    assert "PASS all 6 local-curve configurations" in log and not re.search("FAIL|FATAL|ERROR",log)
    rows=[list(map(int,x)) for x in re.findall(r"PASS curve D=(\d+) Q(\d+) strict=(\d+) tokens=(\d+) stalls=(\d+) invalid=(\d+)",log)]
    assert [a[:3] for a in rows]==[[13,4,1],[32,6,1],[64,4,1],[96,6,1],[96,6,0],[128,6,1]]
    assert all(t>=2000 and s>300 and i>150 for d,q,k,t,s,i in rows)
    return [sum(x[i] for x in rows) for i in [3,4,5]]


def check_grid():
    assert len(read(GRID/"status.json")["passed"])==5
    for t in read(GRID/"status.json")["passed"]:
        body=(GRID/(t+".log")).read_text(encoding="utf8")
        assert "PASS " in body and not any(x in body for x in ("FAIL","FATAL","ERROR:"))
    for k,sha in read(PACK/"manifest.json")["hashes"].items():
        assert timing.sha(PACK/k)==sha
    vectors=[("legacy","wrong=4779 miss=4779/2747 coll=4779/2745"),
             ("profile","wrong=0 miss=0/0 coll=0/0 throttle=0"),
             ("throttle","wrong=0 miss=0/0 coll=0/0 throttle=3073")]
    for case,signature in vectors:assert signature in (MAP/(case+".log")).read_text(encoding="utf8")


def timing_rows():
    for p in sorted((OUT/"timing").glob("*.json")):
        record=read(p)
        directory=Path(record["project"])
        seed=int(record["seed"])
        assert directory.parent in (SIM,ROOT/".sim_out/pds_v8")
        # Early 100 MHz records predate the explicit period field.
        # The routed report and requested period must still agree.
        record.setdefault("period_ns",10.)
        assert record==timing.scan(directory,seed),p
        if directory.parent==SIM:
            strategy=(directory/"strategy.txt").read_text(encoding="utf-8-sig")
            lane={"0":"原始","1":"四路缓存","2":"阈值归约","3":"八路缓存"}[re.search(r"cache=(\d+)",strategy)[1]]
            if "grid_guard=True" in strategy:lane+="＋整表保护"
            if "local_curve=True" in strategy:lane+="＋分组亚像素"
            if "vertical=True" in strategy:lane+="＋竖向分段"
        else:lane="V8 参考"
        yield p,lane,record


def replays():
    for d in sorted(OUT.glob("A3_*")):
        if not (d/"status.txt").is_file():continue
        for p in sorted(d.glob("vs_v8_*.json")):
            ref=read(p)
            synth=Path(ref["pnr_source_dir"])
            assert ref==compare(d,synth)
            strategy=(synth/"strategy.txt").read_text(encoding="utf-8-sig")
            if "grid_guard=True" in strategy:
                text=(d/"swap1_II1_run.log").read_text(encoding="utf-8-sig")
                assert "grid=identity epoch=1 crc=5a0a959d verified=1 commit_wait=3730" in text
            yield d,synth,p,ref


def run(final=False):
    check_grid()
    check_octet()
    check_vertical()
    tokens,stalls,invalid=curve_checks()
    tests=list(replays())
    proof={s.name for d,s,p,o in tests}
    timings=list(timing_rows())
    t=["# PG200 V9 内核时序、吞吐与校正链路证据","",
       "统计对象为 PG2L200H-6 FBB676 独立 720p D96 Q6 核，II=1，5 路 SGM 和 ZNCC11。示例参数基线 30 mm，焦距 1172 px。硬件实测标定包另列。所有 PDS 数字来自布局布线后的 rtr / ror，并与 snr 和整次日志交叉核对。","",
       "## 布局布线","",
       "每行表示一份实际工程。只列已完整采集的报告。Slow 和 Fast 均检查建立、保持及最小脉宽。物理 LUT 为 CLMA 和 CLMS 两处 LUT 槽位总和，含路由占位。DRM 以 415 个网格为分母。","",
       "|工程|周期 ns|种子|Fmax MHz|慢角 WNS ns|慢角 TNS ns|违例点|最差保持 ns|物理 LUT|FF|DRM|APM|LUTM|门禁|",
       "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|"]
    routed=set()
    for path,tag,o in timings:
        d=Path(o["project"])
        if d.parent==SIM:
            assert d.name in proof,"missing A3 cross check "+d.name
            routed.add(d.name)
        ss=o["checks"]["Slow Setup"]
        hold=min(o["checks"][k+" Hold"]["slack"] for k in ["Slow","Fast"])
        u=o["util"]
        t.append(f"|[{tag}]({link(path)})|{o['period_ns']:.3f}|{o['seed']}|{o['fmax_mhz']:.4f}|{ss['slack']:+.3f}|{ss['total_slack']:.3f}|{ss['violations']}|{hold:+.3f}|{u['physical_lut']:,}|{u['ff']:,}|{u['drm_grid']}|{u['apm']}|{u['lutm']}|{'通过' if o['passed'] else '未过'}|")
    if final:assert proof==routed,"some comparison runs do not have PDS records"
    t+=core_choices(timings)
    t+=["","每行链接包含原始工程绝对路径、关键路径两端、六项时序检查和证据文件 SHA-256。门禁还要求资源未越线、无 Adm-4096。I/O 警告中有未约束的复位、按键或 UART 路径，因此只能说明指定内核时钟的时序。综合封装使用测试激励，摄像头、DDR、网口、HDMI 和实际板级 CDC 仍需单独验收。","",
        "## 分组亚像素局部验证","",
        f"[6 组逐拍对照]({link(CURVE/'test.log')}) 核验 {tokens:,} 个输入、{stalls:,} 次停顿和 {invalid:,} 个无效结果。D13、D32、D64、D96 与 D128 覆盖 Q4/Q6、跨组邻居、候选屏蔽和复位。D96 同时检查严格与兼容模式。[源文件指纹]({link(CURVE/'sources.csv')}) 随报告复核。",
        "候选版将三点曲线计算移至每组 8 个视差的局部胜者之后，和末级 WTA 并行。保持原来的时延，目标是缩短从全局胜者索引到曲率的组合路径。只在显式启用 LOCAL_CURVE_V9 的快照内生效。能否改善时序以实测结果为准。","",
        "## 30 帧连续仿真","",
        "每个 A3 目录只算一次连续回放。多条链接表示同一回放与不同 PDS 工程的源文件比较。脚本会逐条核对帧号、输出计数、背压、错误、CRC32，以及各快照的 SHA-256。","",
        "|连续回放|对应 PDS 快照|帧|共同源文件|周期/帧|像素接纳率|100 MHz 折算帧率|","|---|---|---:|---:|---:|---:|---:|"]
    for d,s,p,o in tests:
        flag="已采集" if s.name in routed else "待报告"
        t.append(f"|[{d.name}]({link(d/'swap1_II1_run.log')})|[{s.name}]({link(p)}) {flag}|{o['frames']}|{o['matching_sources']}|{o['cycles']:,}|{100*921600/o['cycles']:.2f}%|{o['frame_rate_per_100MHz']:.3f}|")
    t+=["","60 帧/秒按当前帧周期需 56.53002 MHz，未计入相机采集、DDR 停顿、网络和显示。仿真检查 30 帧 921,600 像素的输出计数与逐帧视差 CRC32，均与 V8 参考一致。不能由此推断所有输入上的逐位等价或整板实拍帧率。",
        "","四路缓存把 96 路中的局部最小值同反馈一起寄存。阈值归约是另一实现，只饱和辅助最小值，聚合路径仍为 7 位。二者只适用于当前 D96、P1=8、代价不超过 63、P2 不超过 44 的验证域。构建在独立快照切换策略，默认 RTL 未启用实验选项。",
        "","## 校正与帧契约","",
        f"- [历史 B3 校正包]({link(PACK/'manifest.json')}) 使用 160×120 实测标定，双方网格坐标按 Q4 存储。Q6 深度分子取整后是 301,778，接口参数沿用 FB_MM_Q4 的旧名。分辨率、主点、焦距、实际基线和小数位必须与逐眼网格配套。",
        f"- [可复现反例]({link(MAP/'legacy.log')}) 使用实测标定和程序像素。64 行缓存、前看 1 行后看 0 行仍有 4,779 个左右成对输出与独立参考不一致。按有效坐标范围改为前看 4 行、后看 5 行，至少需要 12 行。实测 [64 行]({link(MAP/'profile.log')}) 与 [16 行带暂停]({link(MAP/'throttle.log')}) 均为 19,200 个位置零错。后者触发 3,073 拍窗口节流。",
        f"- [五项回归]({link(GRID/'status.json')}) 包括真实 UDP 成帧器的 12 组异常输入、旧表保留、复位中断、早断帧看门狗，以及旧版准入、整机和 UDP 测试。[顶层回放]({link(GRID/'tb_profile_top.log')}) 中先中断一个相机帧，随后一帧 19,200 个校正像素完全一致，记录丢帧一次、提交两次。",
        "- 校正保护为可选单配置。启用 GRID_VERIFY_V9 时须配合内部调度、外部帧描述符、产品校正包 CRC32、完整 32 位 calib_id 与 16 位 cfg_epoch。按 1,024 字节依次发包，逐包等待 ACK，最后等待整表提交。检测到缺包或不相符的表就从第 0 包重发。CRC 用于发现传输差错。V8 网口镜像只有发送路径，不支持此接收协议。",
        "- 720p 保护实验使用独立的恒等网格和固定 epoch 1，含 3,726 个节点、29,808 字节及 30 个分块。测试台在末包固定等待之后再等 3,730 拍才看到提交。该值不包含传输和正在排空的上一帧。没有拿低分辨率标定外推高清测量。",
        "","## 离线复核","",
        "~~~powershell",
        "python -s -B -X utf8 verification/v9_verify/report_silicon.py",
        "python -s -B -X utf8 verification/v9_verify/test_grid_commit.py",
        "python -s -B -X utf8 verification/v9_verify/test_calibrated_remap.py",
        "~~~","",
        "第一条仅读取既有硅片、仿真证据并更新本报告。后两条运行局部 RTL 测试，另建结果目录。生产板下载步骤见 [台架手册](OMNISTEREO_V8_BRINGUP.md)。"]
    ART.write_text(published("\n".join(t)+"\n"),encoding="utf8")
    print("Verified",len(timings),"routed results",len(tests),"manifest pairs",len({d for d,*_ in tests}),"replays")


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--final",action="store_true")
    run(ap.parse_args().final)
