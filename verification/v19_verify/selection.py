"""Choose a verified local station, never guess a mode from the last filename."""
import argparse
import os
from pathlib import Path
import re

from dev_roll import require, read, OUT
from dev_pixels import get, RESULTS, sha, stamp, store
from prove_live import session
import dim_receiver
import station_profile
import station_cores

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
    from camera_policy import PATTERN, enabled
    mix = re.fullmatch(PATTERN, s["run"])
    require((mix or re.fullmatch(r"(?:guard42|osr[12]|osr[23]_guard42|dim42)_\d{8}_\d{6}_\d{6}_s[123]",s["run"]))
            and re.fullmatch(r"trial19_\d{8}_\d{6}_\d{3}",s["wired"]), "bad local run")
    if mix:
        require(enabled(s), "camera / transport mismatch")
        mode = "OSR3"
    else:
        mode = "OSR2" if dim_receiver.enabled(s) else (
            s["run"][:4].upper() if s["run"].startswith("osr") else "OSC9")
    require(s["transport"]==mode and not re.match(r"osr2_\d",s["run"]), "unusable receiver mode")
    entry = dict(proof=name, summary=sha(parent/"summary.json"), run=s["run"],
                 transport=s["transport"], wired=s["wired"], metric_accuracy_proven=False)
    if mode == "OSR3":
        require(re.fullmatch(r"osr3_host_\d{8}_\d{6}_\d{6}\.json", s["host_bridge"])
                and re.fullmatch(r"[a-f0-9]{64}", s["witness"]), "missing native witness")
        entry.update(bridge=s["host_bridge"], witness=s["witness"])
    return entry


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


def bench_failures(row, health):
    """Keep every original failure gate, reporting simultaneous causes independently."""
    panel, flow = row["panel"], row["exposure_flow"]
    problems = []
    if panel["missing"] or not flow["uart_all"]:
        problems.append("网口或绘制的曝光编号缺少串口见证")
    issues = panel["issues"]
    if issues.get("dark_scan"):
        problems.append("板内有扫描未检测到两侧同时有非背景画面，需结合光照检查")
    if set(issues)-{"dark_scan"} or (not panel["internal_ok"] and not issues):
        problems.append("板内扫描或状态校验异常 "+str(issues))
    if not panel["all_match"] and not problems:
        problems.append("板内与串口综合检查未通过")
    if any(health[field] for field in ("recoveries","rebinds","omitted")):
        problems.append("接收期间出现重连、缓冲恢复或进程间丢帧")
    if row["stream_floor_count_10s"]<300:
        problems.append("接收、分析或浏览器绘制的连续十秒新帧不足 300")
    if row.get("cloud") and (row["stages"]["browser_cloud"]["min_count"] or 0)<300:
        problems.append("非空点云连续十秒不足 300 次")
    if not row["min_300"] and not problems:
        problems.append("连续十秒的速率检查未通过")
    return problems


def profile_for(entry, enhanced=None):
    """Read a selected proof only. The receiver still revalidates the session."""
    try:
        current_trial(entry)
    except ValueError as exc:
        raise ValueError("选定后有新的 SRAM 下载尝试。请先为最后一次成功下载核验并选择新凭证。") from exc
    folder = RESULTS/entry["proof"]
    start = get(folder/"start.json")
    binding = get(folder/"summary.json")["binding"]
    require(selected() == entry, "本机选择已改变，请重新启动")
    profile = station_profile.resolve(binding, start, enhanced)
    if profile.enhanced and entry["transport"] == "OSR3":
        require(sha(OUT/entry["bridge"]) == entry["witness"], "OSR3 接收见证已改变，请重新核验主机与固件")
    return profile


def bench(entry, seconds, view=None, *, enhanced=None, receipt=None, parallel_cold=False):
    """Validate the selected receiver against the wire, COM9 and one isolated client."""
    profile = profile_for(entry, enhanced)
    view = view or profile.view
    from run_view import run
    print("本机链路检查，独占读取网口和 COM9，持续",seconds,"秒。不会写入板卡或保存图像。",flush=True)
    print("测试视图",view,"  增强模式",profile.enhanced,flush=True)
    options = profile.bench()
    if parallel_cold:
        options["parallel_cold"] = True
    report = run(entry["proof"],seconds,[view],**options,
                 station_entry=profile.enhanced and view == profile.view)
    evidence = read(report)
    if receipt is not None:
        receipt["chain"] = report
        receipt["chain_sha256"] = sha(OUT/report)
    row, = evidence["measured"]
    profile.check(view,row,evidence["health"])
    current_trial(entry)
    require(selected() == entry, "测速期间本机选择已改变，结果不能代表现有工作站")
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
    if row.get("spatial") is not None:
        print("同帧原生点云上可见模型。以下三项互斥，均不代表尺寸精度。")
        for name,title in (("xyz_facets","双面"),("xyz_pose","待确认姿态"),("xyz_cuboid","完整箱体")):
            m = row["stages"][name]
            print(title,"%.3f FPS"%m["average_hz"],"任意 10 秒最少",m["min_count"],"帧")
        print("模型进入画面",row["spatial"]["painted"],"帧，未绘制",row["spatial"]["withheld"],"帧")
    print("这是实板到本机浏览器的速率检查。屏幕是否可见、箱体尺寸及运动需单独验收。")
    flow=row["exposure_flow"]
    print("首尾显示帧之间，未完整接收",flow["missing_before_accept"],"，未进入分析",flow["skipped_analysis"],
          "，分析后未呈现",flow["skipped_render"],"。串口双方共同见证",flow["uart_common"],"/",flow["span"])
    print("单看传输、分析和浏览器新帧，任意十秒至少",row["stream_floor_count_10s"],"帧。")
    optics=row["panel"].get("illumination")
    if optics:
        print("串口全程左右平均亮度的中位数",optics["left_min_median_max"][1],"/",
              optics["right_min_median_max"][1],"，已到曝光增益上限且仍暗的曝光",
              optics["dark_at_ceiling"],"/",optics["commits"])
    problems=bench_failures(row,evidence["health"])
    if problems:
        raise SystemExit("综合检查未通过。"+"。".join(problems)+"。")
    print(("十分钟" if row["nominal_10min"] else "一分钟短测")+"通过 30 FPS 速度门槛，"+
          ("每个十秒窗口均超过 40 FPS。" if row.get("strict_gt40") else
           "达到 40 FPS，仍有窗口未超过 40。" if row["min_400"] else "未达到 40 FPS 挑战线。"))


def launch(seconds=None, view=None, enhanced=None, *, worker_cores=None, parallel_cold=False):
    if not ACTIVE.is_file():
        raise SystemExit("未找到已选工作站。请先用本机实板凭证执行 selection.py --select <proof19_...>，不会自动使用旧版。")
    try:
        entry = selected()
        # Explicit per-process scope. Never change the existing desktop browser,
        # NIC interrupt routing, system power plan, or the parent shell.
        receipt = dict(proof=entry["proof"], bench_seconds=seconds, completed=False, parallel_cold=parallel_cold)
        if os.environ.get("PG200_SHARED_REFIT", "0") != "0":
            from geometry_v11.v20.reentry import shared_refit
            profile = profile_for(entry, enhanced)
            require(shared_refit.requested() and entry["transport"] == "OSR3" and profile.enhanced and
                    (view is None or view == profile.view), "共享重拟合仅用于 OSR3 增强工位及其默认视图")
            receipt["shared_refit"] = True
            print("首窗重拟合只复用同一批已核验观测。", flush=True)
        if parallel_cold:
            require(entry["transport"] == "OSR3" and profile_for(entry, enhanced).enhanced,
                    "并行搜索仅用于已登记的 OSR3 增强模式")
            print("启用并行找箱。原有交叉复核和撤回条件不变。", flush=True)
            if os.environ.get("PG200_RIM_NATIVE", "0") != "0":
                from geometry_v11.v20.reentry.parallel_nomination import _requested_rim
                receipt["rim_native"] = _requested_rim()
                print("已核对额外立面库，等待工作进程确认", *receipt["rim_native"], flush=True)
        placement = None
        try:
            with station_cores.scope(worker_cores) as placement:
                if placement is not None:
                    receipt["module"] = sha(Path(station_cores.__file__))
                    print("本次工作站进程可用的逻辑核", placement["effective"],
                          "。其他程序和网卡设置不变。", flush=True)
                if seconds is not None:
                    bench(entry, seconds, view, enhanced=enhanced, parallel_cold=parallel_cold,
                          receipt=receipt if placement is not None else None)
                else:
                    profile = profile_for(entry, enhanced)
                    from contest_studio import serve
                    options = profile.live()
                    if parallel_cold:
                        options["parallel_cold"] = True
                    serve(trial19=entry["proof"], **options)
                receipt["completed"] = True
        finally:
            if placement is not None:
                from dev_roll import save
                save("station_placement", dict(receipt, placement=placement, rate_proof=False))
    except (ValueError, KeyError, TypeError, OSError, RuntimeError) as exc:
        raise SystemExit(f"工作站未通过检查。{exc}\n"
                         "若仅更新了接收端且板上程序未变，请关闭接收端后运行 OmniStereo.cmd confirm。"
                         "若已重新下载，请核验最新上板记录。") from exc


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
    action.add_argument("--witness",metavar="OSR3_RUN")
    action.add_argument("--live",action="store_true")
    action.add_argument("--recheck",action="store_true")
    action.add_argument("--bench",type=int,choices=(60,600))
    parser.add_argument("--view",choices=("depth","depth-xyz","depth-full","xyz","full"))
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--enhanced",dest="enhanced",action="store_true",
                         help="Require the E99/42 split surface and header-led client")
    display.add_argument("--basic",dest="enhanced",action="store_false",
                         help="Use the original depth view and single-lane presentation")
    parser.set_defaults(enhanced=None)
    parser.add_argument("--parallel-cold", action="store_true", help="Use two extra workers for enhanced discovery")
    parser.add_argument("--rim-native", action="store_true", help="Use the separately built E99 supplemental wall kernel")
    parser.add_argument("--shared-refit", action="store_true", help="Reuse verified local E99 discovery geometry once")
    parser.add_argument("--worker-cores", help="Logical CPUs for this process only, e.g. 1-7")
    args=parser.parse_args()
    if args.parallel_cold and not (args.live or args.bench):
        parser.error("--parallel-cold requires --live or --bench")
    if args.shared_refit:
        if not (args.live or args.bench) or args.enhanced is False:
            parser.error("--shared-refit requires an enhanced --live or --bench")
        os.environ["PG200_SHARED_REFIT"] = "1"
    if args.rim_native:
        if not args.parallel_cold or args.enhanced is False:
            parser.error("--rim-native requires an enhanced --parallel-cold station")
        # The CLI process owns its environment. Its caller's settings stay intact.
        os.environ["PG200_RIM_NATIVE"] = "1"
    if args.worker_cores is not None and not (args.live or args.bench):
        parser.error("--worker-cores requires --live or --bench")
    if args.view and not args.bench:
        parser.error("--view requires --bench")
    if args.enhanced is not None and not (args.live or args.bench):
        parser.error("display profile requires --live or --bench")
    if args.select:
        choose(args.select)
    elif args.live or args.bench:
        launch(args.bench, args.view, args.enhanced, worker_cores=args.worker_cores,
               parallel_cold=args.parallel_cold)
    else:
        entry = selected()
        if args.inspect:
            print(entry["run"])
        elif args.witness:
            require(entry["transport"]=="OSR3" and entry["run"]==args.witness
                    and entry["witness"]==sha(OUT/entry["bridge"]), "OSR3 witness changed")
            print(entry["bridge"])
        elif args.recheck:
            refresh(entry)
