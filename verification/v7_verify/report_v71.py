"""Write a separate V7.1 status page. Missing artifacts can never pass a gate."""
from evidence import RES,PROD,read
import json,re

report=json.loads(read(RES/"evidence_v7.json"))
batch="20261219_162259_537"
rows=report["pds"][batch]["runs"]
new=RES/"A3_20261219_162743_133"
sims=report["A3_71"]
board_note="V7 UART 诊断通过，见 [真板实测与序号缺口](board_20261219_1649/RESULT.md)。" if report.get("uart_diagnostic",{}).get("pass_diag") else "请复核串口实测记录。"
out=["# V7.1 离线验收进度","",f"取证时间 {report['updated']}。{board_note}","",
     "## PDS 2025.2","","|模式与种子|Fmax MHz|WNS ns|WHS ns|LUT|DRM Grid|APM|时序及资源|",
     "|---|---:|---:|---:|---:|---:|---:|---|"]
for name,r in sorted(rows.items()):
    state="通过" if r['pass_gate'] else "未通过" if r['finished'] else "未完成"
    out.append("|"+"|".join([name]+[str(r.get(k) or "—") for k in
          ("fmax","wns","whs","lut","drm_grid","apm")]+[state])+"|")
out+=["",f"源码快照为 .sim_out/pds_v7/{batch}/src。各模式独立验收。","","## 720p D96 Q6 逐帧核对",""]
def crcs(folder,mode):
    return re.findall(r"crc32=([0-9a-f]{8})",read(folder/f"swap1_{mode}_run.log"))
cross=True
for mode in ("II1","II2"):
    s=sims["swap1_"+mode]
    observed=crcs(new,mode)
    old=crcs(PROD,mode)
    same=len(old)==30 and observed==old[:len(observed)]
    cross=cross and same and s["passed"]
    if not observed:
        out.append(f"- {mode} 尚无完整帧记录。")
        continue
    out.append(f"- {mode} 已记录 {s['n']}/30 帧，最坏 {s['max_cycles']} 拍。与 V7 同序 CRC "+(
        "逐帧一致" if observed and same else "待核实")+"。")
out+=["","## 新种子盲测","","|种子|距离 mm|已落盘|原始通过|拟合接受|替换尺寸|拟合接受并通过|拒测|",
      "|---|---:|---:|---:|---:|---:|---:|---:|"]
for seed,d in report["blind71"].items():
    for distance in ("500","1000","2000","3000"):
        a=d["progress"].get(distance,{})
        out.append("|"+"|".join([seed,distance]+[str(a.get(k,"—")) for k in
            ("n","passed","fit_ok","fit_changed","gated_pass","rejects")])+"|")
out+=["","每个格子的目标为 100 场中至少 95 场通过，必须完整运行。拟合验收不等于实时上位机的额外安全门。"]
finished=all(r["finished"] for r in rows.values()) and all(b["complete"] for b in report["blind71"].values()) and (new/"status.txt").exists()
passed=finished and all(r["pass_gate"] for r in rows.values()) and cross and sims["production_complete"] and all(
    b["pass_gate"] for b in report["blind71"].values()) and report["production_short71"]
verdict="通过本轮离线门槛" if passed else ("未通过" if finished else "未完成，禁止按通过发布")
out+=["","## 综合结果","",verdict+"。不覆盖 DDR 实机、千兆网、HDMI、实体尺寸与真实 60 fps。"]
dest=RES/"V71_STATUS.md"
tmp=dest.with_suffix(".part")
tmp.write_text("\n".join(out)+"\n",encoding="utf8")
tmp.replace(dest)
print(report["updated"],verdict,flush=True)
