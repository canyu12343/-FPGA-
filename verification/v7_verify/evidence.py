"""Summarize only the named runs. Never mix the diagnostic and production A3 results."""
import csv
import json
import re
from pathlib import Path
from datetime import datetime
from collections import Counter

ROOT=Path(__file__).resolve().parents[2]
SIM=ROOT/'.sim_out/v7'
RES=ROOT/'board_test_kit/results_v7'
PNR=ROOT/'.sim_out/pds_v7'
DEV=RES/'A3_20261219_103944_243'
PROD=RES/'A3_20261219_104337_984'
BLIND=RES/'blind_20261219_104740_054'

def read(path):
    if not path.exists():return ''
    data=path.read_bytes()
    return data.decode('utf-16' if data.startswith(b'\xff\xfe') else 'utf-8-sig',errors='replace')

def a3(prod=PROD):
    frames={}
    for swap,folder in ((0,DEV),(1,prod)):
        for ii in (1,2):
            path=folder/f'swap{swap}_II{ii}_run.log'
            rows=[dict(re.findall(r'(\w+)=(\S+)',line)) for line in read(path).splitlines()
                  if line.startswith('frame=') and 'fps_at_100M=' in line]
            frames[swap,ii]=rows
    expected={'ok':'1','drop':'0','rj_err':'0','bad':'0','blocked_rev':'0',
              **dict.fromkeys('cam st fwd rev lrc ref fill'.split(),'921600')}
    base=[r.get("crc32") for r in frames[1,1]]
    out={}
    for (swap,ii),rows in frames.items():
        count=3 if swap==0 else 30
        crc=[r.get("crc32") for r in rows]
        valid=all(r.get('frame')==str(k+1) and all(r.get(i)==v for i,v in expected.items())
                  for k,r in enumerate(rows))
        same=bool(crc) and crc==base[:len(crc)] and all(crc)
        worst=max([int(r['cycles']) for r in rows],default=0)
        out[f"swap{swap}_II{ii}"]=dict(n=len(rows),expected=count,counts_ok=valid and bool(rows),
            crc_matches_prefix=same,max_cycles=worst,mhz_for_60=60*worst/1e6,
            passed=len(rows)==count and same and valid)
    out["production_complete"]=read(prod/"status.txt").strip()=="failed=0" and all(out[f"swap1_II{i}"]["passed"] for i in (1,2))
    return out

def pds():
    out={}
    for tag,modes in (('20261219_103851_559',['ii1','ii2']),('20261219_110218_559',['board']),('20261219_111405_441',['ii1']),('20261219_162259_537',['ii1','ii2'])):
        folder=PNR/tag
        out[tag]=dict(status=read(folder/'status.log').splitlines(),runs={})
        for mode in modes:
            for seed in (2,1,3):
                key=f"{mode}-{seed}"
                log=read(folder/(key+'.log'))
                rpt=next(folder.glob(f'720p96_{mode}_v7_s{seed}_*ns/prj_tasks/pnr_1/report_timing/v6_top_inst.rtr'),None)
                stats=dict(started=bool(log),finished="PDS v7 BUILD DONE" in log,adm4096=log.count("Adm-4096"))
                if rpt:
                    text=read(rpt)
                    ror=read(rpt.parent.parent/'place_route/v6_top_inst.ror')
                    def field(s,pattern):
                        m=re.search(pattern,s)
                        return m.group(1) if m else None
                    stats.update(report=str(rpt.relative_to(ROOT)),
                        all_met=bool(re.search(r'Design Summary\s*:\s*All Constraints Met',text)),
                        fmax=field(text,r'clk_core\s+[\d.]+\s+MHz\s+([\d.]+)\s+MHz'),
                        wns=field(text,r'Setup Summary\(Slow Corner\)[\s\S]*?clk_core\s+clk_core\s+([-\d.]+)'),
                        whs=field(text,r'Hold Summary\(Fast Corner\)[\s\S]*?clk_core\s+clk_core\s+([-\d.]+)'),
                        drm_grid=field(ror,r'\|\s*DRM\(grid\)\s*\|\s*(\d+)\s*\|'))
                    m=re.search(r'\|\s*v6_top_inst\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|',ror)
                    if m: stats.update(zip(['lut','ff','lutm','apm'],m.groups()))
                stats["pass_gate"]=bool(stats['finished'] and stats.get("all_met") and stats.get("lutm")=="0" and not stats["adm4096"]
                    and stats.get('wns') and stats.get('whs') and stats.get("drm_grid") and stats.get("fmax")
                    and float(stats["fmax"])>=100 and int(stats["drm_grid"])<=332 and int(stats["lut"])<=119850 and int(stats["apm"])<=518)
                out[tag]['runs'][key]=stats
    return out

def blind(folder=BLIND,version="v7",seeds=(20261227,20261229)):
    out={}
    for seed in seeds:
        stem=folder/f'unseen_frozen_{version}_seed{seed}'
        dist={}
        for row in csv.DictReader(read(Path(str(stem)+'_scenes.csv')).splitlines()):
            if row.get('pass') not in ('0','1','True','False'): continue
            r=dist.setdefault(row['dist_mm'],dict(n=0,passed=0,rejects=0))
            r["n"]+=1
            r["passed"]+=int(row["pass"] in ("1","True"))
            if version=="v71":
                for field in ("fit_ok","fit_changed","gated_pass"):
                    r[field]=r.get(field,0)+int(row.get(field) or 0)
            r["rejects"]+=int(row["reject"] in ("1","True"))
        end=Path(str(stem)+'_summary.json')
        out[seed]=dict(progress=dist,complete=end.exists(),pass_gate=end.exists() and
            len(dist)==4 and all(r["n"]==100 and r["passed"]>=95 and r.get("gated_pass",100)>=95 for r in dist.values()))
    return out

def main():
    legacy=read(SIM/'legacy3.out')
    t=read(SIM/'temporal.out')
    io=read(SIM/'io5.out')
    paired=[json.loads(s) for s in read(SIM/'paired.out').splitlines() if s.startswith('{')]
    newer=RES/"A3_20261219_162743_133"
    path=PNR/"20261219_110218_559/uart/prj_tasks/pnr_1"
    uart=path/"generate_bitstream/dual_uart_v7.sbit"
    import hashlib
    uartinfo=dict(path=str(uart),sha256=hashlib.sha256(uart.read_bytes()).hexdigest() if uart.exists() else None,
                  timing_met=bool(re.search(r"Design Summary\s*:\s*All Constraints Met",read(path/"report_timing/dual_uart_v7.rtr"))))
    paired71=[json.loads(s) for s in read(SIM/'paired71.out').splitlines() if s.startswith('{')]
    diag_dir=RES/"board_20261219_1649"
    diag=json.loads(read(diag_dir/"summary.json") or "{}")
    measured=(diag_dir/"capture1.bin").is_file() and hashlib.sha256((diag_dir/"capture1.bin").read_bytes()).hexdigest()==diag.get("raw_sha256")
    report=dict(updated=datetime.now().astimezone().isoformat(),
        legacy=[s for s in legacy.splitlines() if "PASS" in s or "FAIL" in s],
        right=read(SIM/'right.out').splitlines(),io=io.splitlines(),
        production_short='ALL_PASS tb_prod_chain_v61' in read(RES/'A1_rtl_regression/tb_prod_chain_v61.log'),
        uart=uartinfo,io71=read(SIM/'io6.out').splitlines(),
        A3_71=a3(newer),blind71=blind(RES/"blind71_20261219_162715_398","v71",(20261231,20270103)),
        compared71=paired71[-1] if paired71 else None,
        production_short71='ALL_PASS tb_prod_chain_v61' in read(RES/'A1_rtl_regression_20261219_162240_092/tb_prod_chain_v61.log'),
        A3=a3(),blind=blind(),pds=pds(),board_measured=measured,uart_diagnostic=diag if measured else {},
        paired_development=paired[-1] if paired else None,temporal=Counter(json.loads(s)['method'] for s in t.splitlines() if s.startswith('{')))
    dst=RES/'evidence_v7.json'
    tmp=dst.with_suffix('.tmp')
    tmp.write_text(json.dumps(report,indent=2),encoding='utf8')
    tmp.replace(dst)
    print(report["updated"],json.dumps(report["A3_71"]),json.dumps(report["blind71"]),flush=True)

if __name__=="__main__":
    main()
    import runpy
    runpy.run_path(str(Path(__file__).with_name("report_v71.py")))
