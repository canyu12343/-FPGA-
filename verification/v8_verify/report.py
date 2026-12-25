"""Evidence reporter. Reads pinned runs. Does not start a build or touch the board."""
from pathlib import Path
import csv, hashlib, re, json, datetime, os

ROOT=Path(__file__).resolve().parents[2]
SIM=ROOT/'.sim_out/v8'
RES=ROOT/'board_test_kit/results_v8'
IO=ROOT/'hardware/pds_board_vga64/io_v8'
IOID='io_20261219_214859_963'
BIT_SHA='709d8d4576527f8ec465752f3af18f5744b5bdc4e279565b58857e2bb6fd626e'
TESTID='verify_20261219_214844_439'
CHAIN=SIM/'chain_20261219_215244_717'
BLIND=RES/'blind_20261219_214309_467'


def read(p):
    return p.read_text(encoding='utf-8-sig',errors='replace') if p.exists() else ''


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def board(run):
    folder=SIM/run
    pnr=folder/'prj_tasks/pnr_1'
    rtr=read(pnr/'report_timing/io_v8.rtr')
    ror=read(pnr/'place_route/io_v8.ror')
    bit=pnr/'generate_bitstream/io_v8.sbit'
    log=read(folder/'build.log')
    clocks={}
    for n,f,slack in re.findall(r'^\s*(\w+)\s+[\d.]+ MHz\s+([\d.]+) MHz\s+[\d.]+\s+[\d.]+\s+([-\d.]+)',rtr,re.M):
        clocks[n]=[float(f),float(slack)]
    drm=re.search(r'DRM\(grid\)\s*\|\s*(\d+)',ror)
    drm=int(drm[1]) if drm else None
    drc=sorted(set(re.findall(r'^(?:E: [^:]+|C: DRC-\d+|W: Adm-40(?:88|96))',log,re.M)))
    pins=re.findall(r'PAP_IO_LOC\} \{(\w+)\}',read(folder/'src/io_v8.fdc'))
    tests=SIM/TESTID
    rtl=[ROOT/f for f in read(IO/'sources.txt').splitlines()]
    current=(read(folder/'src/sources.txt')==read(IO/'sources.txt')) and all((folder/'src'/p.name).exists() and digest(folder/'src'/p.name)==digest(p)
                for p in rtl+[IO/'io_v8.fdc',IO/'build.tcl'])
    verified={Path(row['Path']).name:row['Hash'].lower() for row in
              csv.DictReader(read(tests/'source_hashes.csv').splitlines())}
    same=all(verified.get(p.name)==digest(p) for p in rtl)
    chain_files={Path(row['Path']).name:row['Hash'].lower() for row in
                 csv.DictReader(read(CHAIN/'hashes.csv').splitlines())}
    chain_ok=all(chain_files.get(p.name)==digest(p) for p in rtl if p.name!='io_clocks_v8.v') and (
        'PASS paired DVP' in read(CHAIN/'chain.log') and 'PASS 614400' in read(CHAIN/'pixels.log'))
    gate=(chain_ok and len(pins)==len(set(pins))==80 and current and same and
          read(tests/'status.txt').startswith('PASS') and
          all('PASS' in read(tests/(t+'.log')) for t in ('video','mac','control','capture','wire','feedback'))
          and set(drc)<={'C: DRC-2024'} and
          all(n in clocks and clocks[n][0]>=freq and clocks[n][1]>=0 for n,freq in
              dict(cam1_pclk=56,cam2_pclk=56,clk_27m=27,pix74=74.25,mac125=125).items())
          and 'All Constraints Met' in rtr and 'IO_V8_COMPLETE' in log and
          'pass=True' in read(folder/'status.txt') and
          drm is not None and drm<=332 and bit.exists() and bit.stat().st_size==9188552 and digest(bit)==BIT_SHA)
    return dict(id=run,clocks=clocks,drm=drm,critical=drc,pin_count=len(pins),
                current=current,tests_match=same,chain_ok=chain_ok,eligible=bool(gate),
                image=str(bit),sha256=digest(bit) if bit.exists() else None)


def summary():
    b=board(IOID)
    now=datetime.datetime.now().astimezone().isoformat(timespec='seconds')
    lines=['# V8 工程进度', '',f'读取于 {now}。无下载操作。','',
           '## 双目 VGA 采集、HDMI 预览与 RGMII 发送','',
           f"目标快照 {IOID}。可进入台架测试 {b['eligible']}。DRM 格位 {b['drm']} / 415。",
           '通过条件包括时钟频率、内部时序、关键 DRC、资源、源码哈希以及独立仿真。外部建立保持、链路与图像仍待实测。','']
    for k,(f,s) in b['clocks'].items():
        lines.append(f'- {k} 内部 Fmax {f} MHz，建立余量 {s} ns')
    if b['eligible']:
        lines.extend(['',f"候选 SHA-256 为 `{b['sha256']}`。"])
    lines.append('')
    for test in ['control','capture','video','mac','wire','feedback']:
        msg=next((x for x in read(SIM/TESTID/(test+'.log')).splitlines() if 'PASS' in x or 'FATAL' in x),'待核对')
        lines.append(f'- {test} {msg}')
    lines.append('- 双目完整帧到网口逐像素对拍 '+('通过' if b['chain_ok'] else '待核对'))
    loop=json.loads(read(SIM/'loopback.log') or '{}')
    lines.extend(['- Windows 本机 UDP 回环 '+str(loop.get('complete','?'))+'/90，'+str(round(loop.get('fps',0),3))+' 对/秒，无 PHY。',
                  '- 电脑端合成 VGA 标定、D96 整链及空场景拒测 '+('通过' if 'PASS VGA D96' in read(SIM/'test_host_full.log') else '待核对'),
                  '- D32 及 D96 生产链短测 '+('通过' if 'ALL_PASS tb_prod_chain_v61' in read(RES/'A1_rtl_regression_20261219_215028_817/tb_prod_chain_v61.log') else '待核对')])
    lines+=['','## 720p D96 Q6 独立核心，目标 100 MHz','','|策略|种子|Fmax MHz|WNS ns|通过|','|---|---|---:|---:|---|']
    for tag,guide,seeds in [('20261219_200802_285',32,[1,2,3]),('20261219_214944_723',12,[2])]:
        folder=ROOT/'.sim_out/pds_v8'/tag
        for seed in seeds:
            name=f'720p96_ii1_v7_s{seed}_10p000ns'
            text=read(folder/name/'prj_tasks/pnr_1/report_timing/v6_top_inst.rtr')
            match=re.search(r'clk_core\s+100.0000 MHz\s+([\d.]+) MHz\s+[\d.]+\s+[\d.]+\s+([-\d.]+)',text)
            f,s=match.groups() if match else ('—','—')
            verdict='通过' if 'All Constraints Met' in text else ('未通过' if match else '待出报告')
            lines.append(f'|fanout {guide}|{seed}|{f}|{s}|{verdict}|')
    new=read(RES/'A3_20261219_200801_791/swap1_II1_run.log')
    old=read(ROOT/'board_test_kit/results_v7/A3_20261219_104337_984/swap1_II1_run.log')
    crcs=lambda text:re.findall('crc32=([a-f0-9]{8})',text)
    frames=[x for x in new.splitlines() if x.startswith("frame=")]
    same=(len(frames)==len(crcs(new))==30 and crcs(new)==crcs(old) and
          all(all(word in x.split() for word in ['ok=1','cycles=942167','drop=0','rj_err=0','bad=0']) for x in frames))
    lines+=['',f'II=1 连续 30 帧与 V7 的 CRC 一致性 {same}。','',
            '## 冻结计量盲测','','|种子|距离 mm|样本|原始通过|拟合通过且达标|启用校正|原始拒测|拟合未确认|','|---|---|---:|---:|---:|---:|---:|---:|']
    for seed in (20270211,20270213):
        rows=list(csv.DictReader(read(BLIND/f'unseen_frozen_v8_seed{seed}_scenes.csv').splitlines()))
        for z in (500,1000,2000,3000):
            q=[r for r in rows if r.get('dist_mm')==str(z) and r.get('pass') in ('0','1') and r.get('gated_pass') in ('0','1') and None not in r.values()]
            def n(k):return sum(r[k]=='1' for r in q)
            applied=sum(r['phase_reason']=='cross_validated' for r in q)
            lines.append(f"|{seed}|{z}|{len(q)}|{n('pass')}|{n('gated_pass')}|{applied}|{n('reject')}|{len(q)-n('fit_ok')}|")
    lines+=['','每格要求 100 场，至少 95 场原始及拟合门控后均通过。分母含拒测。未满 100 场不得称为最终通过率。拟合未确认包含原始拒测。实机还检查运动和轮廓偏移，本表的门控列只用盲测日志中的 fit_ok。']
    for name,content in [('STATUS.md','\n'.join(lines)+'\n'),('board.json',json.dumps(b,indent=2))]:
        p=RES/name
        tmp=p.with_suffix(f'.{os.getpid()}.tmp')
        tmp.write_text(content,encoding='utf8')
        tmp.replace(p)


if __name__=='__main__':
    summary()

