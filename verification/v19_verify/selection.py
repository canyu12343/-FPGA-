"""Choose a verified local station, never guess a mode from the last filename."""
import argparse
import os
from pathlib import Path
import re

from dev_roll import require, read, OUT
from dev_pixels import get, RESULTS, sha, stamp, store
from prove_live import session

ACTIVE = OUT/"active_station.json"
PROOF = re.compile(r"proof19_\d{8}_\d{6}_\d{6}")


def data(name):
    require(PROOF.fullmatch(name), "bad local selection")
    parent = RESULTS/name
    require(parent.resolve(strict=True)==parent, "proof path")
    summary = get(parent/"summary.json")
    s = summary["binding"]
    require(summary["hardware_matches"] is True and summary["matched"] == summary["validated"] >= 120
            and summary["rate"]["delivered_hz"] >= 30 and not summary["hardware_errors"]
            and summary["accuracy_verified"] is False, "station did not qualify")
    require(re.fullmatch(r"(?:guard42|osr[12]|osr2_guard42)_\d{8}_\d{6}_\d{6}_s[123]",s["run"])
            and re.fullmatch(r"trial19_\d{8}_\d{6}_\d{3}",s["wired"]), "bad local run")
    mode = s["run"][:4].upper() if s["run"].startswith("osr") else "OSC9"
    require(s["transport"]==mode and not re.match(r"osr2_\d",s["run"]), "unusable receiver mode")
    return dict(proof=name, summary=sha(parent/"summary.json"), run=s["run"],
                transport=s["transport"], wired=s["wired"], metric_accuracy_proven=False)


def current_trial(record):
    # Never use an older activation after a later programming attempt,
    # including an interrupted load. A cable scan alone changes no SRAM.
    folder = RESULTS/record["wired"]
    completed = (folder/"result.txt").stat().st_mtime_ns
    for pattern in ("trial19_*/load.tcl", "wired_*/load.tcl"):
        require(not any(f.stat().st_mtime_ns>completed for f in RESULTS.glob(pattern)),
                "another program operation occurred since this station was selected")


def selected():
    require(ACTIVE.resolve(strict=True)==ACTIVE,"redirected station")
    info = get(ACTIVE)
    require(data(info["proof"]) == info, "selection changed")
    return info


def choose(name):
    entry = data(name)
    current_trial(entry)
    session(name)
    current_trial(entry)
    require(ACTIVE.resolve()==ACTIVE,"redirected station")
    if ACTIVE.exists():
        selected()
    candidate = OUT/("selection_"+stamp()+".json")
    store(candidate, entry)
    current_trial(entry)
    os.replace(candidate, ACTIVE)
    require(selected() == entry, "failed to select proof")
    print("Selected",entry["proof"],entry["transport"],"for this receiver only.",flush=True)


def bench(entry, seconds, view="depth"):
    """Validate the selected receiver against the wire, COM9 and one isolated client."""
    from run_view import run
    print("本机链路检查，独占读取网口和 COM9，持续",seconds,"秒。不会写入板卡或保存图像。",flush=True)
    report = run(entry["proof"],seconds,[view],False,"iocp",18719,
                 pipeline=True,nic=True,query_com9=True)
    evidence = read(report)
    row, = evidence["measured"]
    print("所选协议",entry["transport"],"   结果",report)
    for stage, title in (("rx","整帧接收"),("analysis","分析完成"),("browser","浏览器新帧"),
                         ("live_cuboid","本帧模型"),("browser_cuboid","浏览器模型"),
                         ("live_pose","仅本帧姿态"),("browser_pose","浏览器仅姿态")):
        m = row["stages"][stage]
        print(title, "%.3f FPS"%m["average_hz"], "任意 10 秒最少",m["min_count"],"帧")
    print("内部分屏更新 %.2f Hz"%row["panel"]["preview_hz"],"驱动丢包",row["nic"]["driver_discards"],
          "接收至绘制回调 P95",row["rx_to_animation_ms"][1],"ms")
    if row.get("cloud"):
        rate = row["stages"]["browser_cloud"]
        print("本帧非空点云 %.3f FPS"%rate["average_hz"],"任意 10 秒最少",rate["min_count"],
              "帧，空帧",row["cloud"]["empty"])
    print("这是实板到本机浏览器的速率检查。屏幕是否可见、箱体尺寸及运动需单独验收。")
    flow=row["exposure_flow"]
    print("首尾显示帧之间，未完整接收",flow["missing_before_accept"],"，未进入分析",flow["skipped_analysis"],
          "，分析后未呈现",flow["skipped_render"],"。串口双方共同见证",flow["uart_common"],"/",flow["span"])
    if not row["panel"]["all_match"] or not flow["uart_all"]:
        raise SystemExit("未通过，串口或显示计数与网口接收帧不一致。")
    if any(evidence["health"][field] for field in ("recoveries","rebinds","omitted")):
        raise SystemExit("接收期间发生过重连、缓冲恢复或进程间丢帧，不能算整段稳定运行。")
    if not row["min_300"]:
        raise SystemExit("未通过，至少一个 10 秒窗口不足 300 个完整新帧。")
    print(("十分钟" if row["nominal_10min"] else "一分钟短测")+"通过 30 FPS 速度门槛，"+
          ("也达到 40 FPS 挑战线。" if row["min_400"] else "未达到 40 FPS 挑战线。"))


def refresh(entry):
    """Rebind after receiver code changes, never after another SRAM attempt."""
    from prove_live import run
    current_trial(entry)
    print("核对本次上板记录、网口和 COM9，保持板上程序不变。", flush=True)
    result = run(entry["wired"], seconds=20, reader="iocp")
    require(result["hardware_matches"],"new evidence rejected")
    require(entry==selected(),"station selection changed during verification")
    current_trial(entry)
    choose(result["proof_name"])


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    action=parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--select",metavar="PROOF")
    action.add_argument("--inspect",action="store_true")
    action.add_argument("--live",action="store_true")
    action.add_argument("--recheck",action="store_true")
    action.add_argument("--bench",type=int,choices=(60,600))
    parser.add_argument("--view",choices=("depth","depth-xyz","depth-full","xyz","full"))
    args=parser.parse_args()
    if args.view and not args.bench:
        parser.error("--view requires --bench")
    if args.select:
        choose(args.select)
    else:
        entry = selected()
        if args.inspect:
            print(entry["run"])
        elif args.recheck:
            refresh(entry)
        elif args.bench:
            current_trial(entry)
            bench(entry, args.bench, args.view or "depth")
        else:
            current_trial(entry)
            from contest_studio import serve
            serve(trial19=entry["proof"], show=True, history=False, reader="iocp", chart=True)
