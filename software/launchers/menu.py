"""Windows station menu. Only explicit, known actions may start another program."""
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
MENU = {
    "check":   ("离线检查目录、工程清单和相机绑定", "verification/check_layout.py"),
    "prepare": ("首次使用，编译本机接收和几何库", "verification/v11_verify/prepare_station.py"),
    "review":  ("回看本机已归档的走廊开发组", "Open_Corridor_Review.cmd"),
    "live":    ("比赛工作站，接收 FPGA 实时数据", "Open_Contest_Studio.cmd"),
    "metric":  ("启动经典计量工作站，和 live 二选一", "Open_Metric_Station.cmd"),
    "eyes":    ("双目取景，需要先启动 metric", "Open_Stereo_Eyes.cmd"),
    "model":   ("箱体模型，需要先启动 metric", "Open_Parcel_View.cmd"),
    "bench":   ("实板链路测速 60 秒，须先退出接收程序", "verification/v19_verify/station.ps1"),
    "confirm": ("仅复核当前板卡与接收程序，须先退出接收程序", "verification/v19_verify/station.ps1"),
    "sort":    ("离线分拣演示，可打印 A4 分区牌", "software/sorting_demo/index.html"),
    "restore": ("恢复本机已核验的板上 SRAM，另需确认", "Restore_PG200_SRAM.cmd"),
}


def show():
    print("\nOmniStereo  /  PG200 双目测量\n")
    for i, (key, (label, _)) in enumerate(MENU.items(), 1):
        n = str(i) if key != "restore" else "-"
        print(f"  {n}  {key:<9} {label}")
    print("\n命令行示例    OmniStereo.cmd check")
    print("回看只读本机开发组，实时入口不会自动切到回看。")
    print("恢复板卡须手动输入 restore，关机前请先退出接收程序。\n")


def commands(key):
    target = MENU[key][1]
    if target.endswith(".cmd"):
        script = Path("software", "launchers", target)
        command = ["cmd.exe", "/d", "/c", str(script)]
    elif target.endswith(".html"):
        script = Path(target)
        command = [sys.executable, "-s", "-B", "-m", "webbrowser", "-t", (ROOT / script).as_uri()]
    elif target.endswith(".ps1"):
        script = Path(target)
        command = ["pwsh.exe", "-NoProfile", "-NonInteractive", "-File", str(script),
                   "-Recheck" if key == "confirm" else "-Bench"]
    else:
        script = Path(target)
        command = [sys.executable, "-s", "-B", "-X", "utf8", "-u", str(script)]
        if key == "prepare":
            command.extend(("--kernels-only","--v19"))
    if not (ROOT / script).is_file():
        raise SystemExit(f"缺少 {script}，请确认工程已完整检出。")
    return command


def main(argv):
    if argv in (["-h"], ["--help"], ["/?"]):
        show()
        return 0
    if argv == ["--dry-run"]:
        for key in MENU:
            print(f"{key:<9} {subprocess.list2cmdline(commands(key))}")
        return 0
    if len(argv) > 1:
        raise SystemExit("一次只选一个入口，使用 --help 查看用法。")
    interactive = not argv
    if interactive:
        show()
        try:
            key = input(f"输入编号 1–{len(MENU)-1} 或名称，回车退出 > ").strip().lower()
        except EOFError:
            return 0
        if not key:
            return 0
        if key in {str(i) for i in range(1, len(MENU))}:
            key = list(MENU)[int(key)-1]
    else:
        key = argv[0].lower()
        if key == "--check":
            key = "check"
    if key not in MENU:
        raise SystemExit("未识别的操作。运行 OmniStereo.cmd --help 查看入口。")
    code = subprocess.call(commands(key), cwd=ROOT)
    if interactive and (key in {"bench","confirm"} or code == 0 and key in {"check", "prepare"}):
        input("按回车键关闭窗口。")
    return code


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
