"""Bind three matching internal PDS seeds and the conditional pin envelope.

Never promotes a project to field or calibrated status, never programs hardware.
"""
from io_contract import collect
from report_station_pds import verify,V9,ROOT,SIM,sha,read,need,rel,sta,saved,text
import argparse,json,re
from pathlib import Path
REFERENCE=("live_pds_20261220_175229_934","live_pds_20261220_182958_605","live_pds_20261220_183001_728")
REJECT="live_pds_20261220_165706_324"
ROUTE=lambda tag:V9/("route_"+tag+".json")
CLOCKS=("clk_27m","cam1_pclk","cam2_pclk","pix74","mac125")
EXCEPT={"build.ps1","build.tcl","depth_profile.vh","phy_v8.v","sources.txt"}


def rtl(r):
    return {n:v for n,v in r["sources"].items() if n not in EXCEPT}


def summary(names):
    key=names[0].split("_")[0]
    need(len(names)==3 and key in ("live","gbe") and all(n.startswith(key+"_pds_") for n in names),"profile")
    pins=collect(names,None)
    confirm=V9/("pins_all_"+key+".json")
    need(read(confirm)==pins,"pin report changed")
    base=verify(REFERENCE[0])
    # Historical negative control only. Its UART hardware was replaced. It
    # must never pass preflight against the current integration. Check the
    # archived hashes AND parse its original resource and timing files.
    need(sha(ROUTE(REJECT))=="188c5d9c1258dd8aae8f789645e8ecd36d03aff9888567506b04392a1249c50e",
         "different archived fixture")
    old=read(ROUTE(REJECT))
    need(old["project"]==REJECT and old["sources"]==saved(SIM/REJECT) and
         all(sha(ROOT/k)==v for k,v in old["evidence"].items()) and
         old["sources"]["latency_uart_v9.v"]!=base["sources"]["latency_uart_v9.v"],"archived snapshot")
    original=lambda ext:text(next(ROOT/k for k in old["evidence"] if k.endswith(ext)))
    timing,resource,passed=sta(original(".rtr"),original(".ror"),CLOCKS)
    need(not old["internal_pass"] and passed and old["clocks"]==timing and old["resources"]==resource
         and old["gates"]["lut"] is False and resource["lutm"]==44,"rejected build")
    data={}
    for name in names:
        route=read(ROUTE(name))
        need(rtl(route)==rtl(base) and set(route["clocks"])==set(CLOCKS) and
             route["internal_pass"] and not route["calib_id"] and not route["physical_tested"]
             and not route["external_timing_verified"],"routed logic or status")
        need((route["sources"]["phy_v8.v"]==base["sources"]["phy_v8.v"])==(key=="live"),"wrong PHY")
        need(len(route["unconstrained_ports"])==28 and not any(route["io_delays"].values()),"review I/O changes")
        timing=route["clocks"]
        checks=[c for k in timing.values() for c in k["checks"].values()]
        need(len(checks)==30 and all(t["violations"]==0 and t["total_slack"]==0 and t["slack"]>=0
             and t["endpoints"]>0 for t in checks),"multi-corner failure")
        def worst(term):
            return min(c["slack"] for z in timing.values() for n,c in z["checks"].items() if n.endswith(term))
        data[name]=dict(seed=route["seed"],sha256=route["sha256"],route=sha(ROUTE(name)),resource=route["resources"],
                        slow=[timing[k]["checks"]["Slow Setup"]["slack"] for k in CLOCKS],
                        hold=worst("Hold"),mpw=worst("Pulse Width"),setup=worst("Setup"))
    need([x["seed"] for x in data.values()]==[1,2,3],"incomplete set")
    return dict(family=key,archive=sha(ROUTE(REJECT)),matching_files=len(rtl(base)),
                pins=sha(confirm),clocks=list(CLOCKS),rows=data,internal_only=True,
                calibrated=False,field_verified=False,external_verified=False)


def lines(d):
    key=d["family"]
    order="、".join(d["clocks"])
    title={"live":"原协商逻辑","gbe":"实际协商千兆全双工才发送"}[key]
    io=read(V9/("pins_all_"+key+".json"))
    e=io["envelope"]
    summary=f"## {title}\n\n"
    summary+=f"以下均为恒等映射的整机工程。五列 setup 按 {order} 排列，单位为 ns。Hold 和 MPW 取所有时钟、两个角中的最小值。每个种子核对 30 组时序检查。所有行 LUTM 为 0。\n\n"
    summary+="|种子与原始摘要|物理 LUT|FF|DRM Grid|APM|27 MHz|左 PCLK|右 PCLK|74.25 MHz|125 MHz|Hold|MPW|\n"
    summary+="|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
    for name,r in d["rows"].items():
        fields=[str(r["resource"][k]) for k in ("lut","ff","grid","apm")]
        fields.extend(f"{v:.3f}" for v in [*r["slow"],r["hold"],r["mpw"]])
        summary+=f"|[{r['seed']}](../verification/board_test_kit/results_v9/route_{name}.json)|"+"|".join(fields)+"|\n"
    a,b=io["rgmii_if_exactly_2000_no_other_costs"]
    summary+=f"""
[三种子 I/O 核对](../verification/board_test_kit/results_v9/pins_all_{key}.json)的条件结果以 ps 表示。

- DVP 至少需要建立 {e['dvp_all_setup_ps']:g} 和保持 {e['dvp_all_hold_ps']:g}。
- HDMI 若按上升沿采样，可用时间分别为 {e['video_if_rising_before_ps']:g} 和 {e['video_if_rising_after_ps']:g}。
- RGMII 可接受采样偏移位于 ({e['rgmii_required_delay_above_ps']:g}, {e['rgmii_required_delay_below_ps']:g})。在恰好 2,000 ps 的假设下，两侧剩余 {a:g} 和 {b:g}。当前没有扣板级损耗与接收端要求。
- 共 {d['matching_files']} 个工件与首个内部通过的整机版本相符。构建脚本、清单、绝对路径头文件及单独比较的 PHY 源码不计入此数。原始数据和位流哈希保存在[此组凭据](../verification/board_test_kit/results_v9/board_{key}.json)。
"""
    return summary


def run():
    cli=argparse.ArgumentParser()
    cli.add_argument("--gbe",nargs=3,metavar=("S1","S2","S3"))
    cli.add_argument("--check",action="store_true")
    o=cli.parse_args()
    for tags in [REFERENCE]+([o.gbe] if o.gbe else []):
        result=summary(tags)
        key=result["family"]
        path=V9/("board_"+key+".json")
        md=ROOT/"docs"/("V9_BOARD_"+key.upper()+".md")
        content=("# PG200 整机内部时序记录\n\n[外部接口假设和现场约束](V9_BOARD_IO_REVIEW.md)必须一并阅读。\n\n"+lines(result))
        if not o.check:
            if not path.exists():
                with path.open("x") as w:json.dump(result,w,indent=2)
            if not md.exists():
                with md.open("x",encoding="utf8") as w:w.write(content)
        need(read(path)==result and md.read_text(encoding="utf8")==content,"sealed summary mismatch")
        print("PASS",key,sha(path),sha(md))


if __name__=="__main__":run()

