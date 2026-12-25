#!/usr/bin/env python3
"""
uart_live_viewer.py — 成员 C: Phase 0 串口实时看图上位机 (无需 pyserial)

通过调用 Windows 内置 .NET System.IO.Ports.SerialPort 持续读取 COM9 串口流，
实时解析 01_code 输出的 80x60 `THUMB-CAM1` / `THUMB-CAM2` / `THUMB-DISP` 与状态行，
在桌面弹窗实时同框显示摄像头灰度图 + Turbo 伪彩色视差图 + 丢拍统计。

快捷键:
  [A] 切换夜间自动对比度拉伸 / 原始亮度显示
  [S] 保存当前帧高清对比图至 software/host_pc/uart_out/
  [Q] 或 [ESC] 退出
"""

import argparse
import os
import re
import subprocess
import sys
import threading
import time
import numpy as np
import cv2


def list_serial_ports():
    try:
        out = subprocess.check_output(
            ["powershell", "-NoProfile", "-Command", "[System.IO.Ports.SerialPort]::GetPortNames() -join ','"],
            text=True,
            timeout=3,
        ).strip()
        return [p.strip() for p in out.split(",") if p.strip()]
    except Exception:
        return ["COM9"]


PS_SERIAL_READER = r"""
$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$sp = New-Object System.IO.Ports.SerialPort('{PORT}', {BAUD}, 'None', 8, 'One')
$sp.ReadBufferSize = 65536
$sp.ReadTimeout = 500
$sp.Open()
try {{
    while ($true) {{
        try {{
            $line = $sp.ReadLine()
            [Console]::WriteLine($line)
        }} catch [System.TimeoutException] {{
            # continue waiting
        }}
    }}
}} finally {{
    if ($sp.IsOpen) {{ $sp.Close() }}
}}
"""


class StreamFrameParser:
    """增量行状态机解析 THUMB-CAM1 / THUMB-CAM2 / THUMB-DISP 与遥测状态行."""

    def __init__(self, width: int = 80, height: int = 60):
        self.width = width
        self.height = height
        self.need_chars = width * height * 2
        self.mode = None
        self.hex_buf = []
        self.hex_len = 0

        self.cam1 = None
        self.cam2 = None
        self.disp = None
        self.frame_seq = 0
        self.last_cam_line = "waiting..."
        self.last_result = "-"
        self.pass_cnt = 0
        self.fail_cnt = 0

    def feed_line(self, raw_line: str):
        s = raw_line.strip()
        if not s:
            return False

        # 状态行识别 (返回 "tele" 触发底部栏即时刷新)
        if s.startswith("cam frames"):
            self.last_cam_line = s
            return "tele"
        elif s == "RESULT=PASS":
            self.last_result = "PASS"
            self.pass_cnt += 1
            return "tele"
        elif s == "RESULT=FAIL":
            self.last_result = "FAIL"
            self.fail_cnt += 1
            return "tele"

        matched_tag = None
        for tag in ("THUMB-CAM1", "THUMB-CAM2", "THUMB-DISP"):
            if tag in s:
                matched_tag = tag
                break
        if matched_tag is not None:
            self.mode = matched_tag
            self.hex_buf = []
            self.hex_len = 0
            return "tele"

        if self.mode is not None:
            if re.fullmatch(r"[0-9a-fA-F]+", s):
                self.hex_buf.append(s)
                self.hex_len += len(s)
                if self.hex_len >= self.need_chars:
                    joined = "".join(self.hex_buf)[: self.need_chars]
                    arr = np.fromiter(
                        (int(joined[i : i + 2], 16) for i in range(0, self.need_chars, 2)),
                        dtype=np.uint8,
                    ).reshape((self.height, self.width))
                    if self.mode == "THUMB-CAM1":
                        self.cam1 = arr
                    elif self.mode == "THUMB-CAM2":
                        self.cam2 = arr
                    elif self.mode == "THUMB-DISP":
                        self.disp = arr
                    self.mode = None
                    self.frame_seq += 1
                    return "thumb"
            else:
                # 遇到非十六进制行则中止当前不完整块
                self.mode = None
        return None


def render_canvas(parser: StreamFrameParser, auto_contrast: bool = True, scale: int = 6):
    w_px, h_px = parser.width * scale, parser.height * scale
    if parser.cam1 is not None:
        img = parser.cam1.copy()
        c_min, c_max, c_mean = int(img.min()), int(img.max()), float(img.mean())
        if auto_contrast and c_max > c_min:
            img = np.clip((img.astype(np.float32) - c_min) * (255.0 / (c_max - c_min)), 0, 255).astype(np.uint8)
        left_bgr = cv2.cvtColor(cv2.resize(img, (w_px, h_px), interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)
    else:
        c_min = c_max = 0
        c_mean = 0.0
        left_bgr = np.zeros((h_px, w_px, 3), dtype=np.uint8)
        cv2.putText(left_bgr, "Waiting THUMB-CAM1...", (40, h_px // 2 - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (180, 180, 180), 2)
        cv2.putText(left_bgr, "Press Board RST Key to Capture!", (30, h_px // 2 + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 220, 255), 2)

    if parser.disp is not None:
        d = parser.disp
        gt31 = int(np.sum(d > 31))
        norm = np.clip(d.astype(np.float32) * (255.0 / 31.0), 0, 255).astype(np.uint8)
        col = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
        col[d > 31] = (255, 0, 255)  # 溢出/丢拍像素醒目标记亮洋红
        right_bgr = cv2.resize(col, (w_px, h_px), interpolation=cv2.INTER_NEAREST)
    else:
        gt31 = -1
        right_bgr = np.zeros((h_px, w_px, 3), dtype=np.uint8)
        cv2.putText(right_bgr, "Waiting THUMB-DISP...", (40, h_px // 2 - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (180, 180, 180), 2)
        cv2.putText(right_bgr, "01_code dumps THUMB once on boot/RST", (20, h_px // 2 + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 220, 255), 2)

    # 顶部小标签
    mode_tag = "AutoContrast ON" if auto_contrast else "Raw Luma"
    cv2.putText(left_bgr, f"OV5640 CAM1 ({mode_tag})", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 180), 2)
    cv2.putText(right_bgr, "Disparity Turbo [0..31] (Magenta=>31)", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (255, 255, 255), 2)

    combo = np.hstack([left_bgr, right_bgr])
    bar = np.full((62, combo.shape[1], 3), 24, dtype=np.uint8)
    line1 = (
        f"Updates={parser.frame_seq} | RESULT={parser.last_result} (P:{parser.pass_cnt} F:{parser.fail_cnt}) | "
        f"CAM1 min/max/mean={c_min}/{c_max}/{c_mean:.1f} | Overflow(>31)={gt31}/4800"
    )
    line2 = f"{parser.last_cam_line}    [A] AutoContrast   [S] Save PNG   [Q/ESC] Quit"
    cv2.putText(bar, line1, (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 230, 255), 1)
    cv2.putText(bar, line2, (12, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (200, 200, 200), 1)
    return np.vstack([combo, bar])


def run_live_serial(port: str, baud: int, out_dir: str, auto_contrast: bool):
    import tkinter as tk
    from tkinter import ttk
    from PIL import Image, ImageTk

    os.makedirs(out_dir, exist_ok=True)
    parser = StreamFrameParser()
    lock = threading.Lock()
    state = {
        "dirty": True,
        "auto_contrast": auto_contrast,
        "closing": False,
        "proc": None,
        "stop_ev": None,
        "capturing": False,
        "capture_msg": "",
        "last_thumb_time": 0.0,
        "last_seq_seen": 0,
    }

    def _stop_proc():
        if state["stop_ev"] is not None:
            state["stop_ev"].set()
        proc = state["proc"]
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=1.2)
            except Exception:
                proc.kill()
        state["proc"] = None

    def _start_proc(sel_port: str):
        _stop_proc()
        stop_ev = threading.Event()
        state["stop_ev"] = stop_ev
        ps_cmd = PS_SERIAL_READER.format(PORT=sel_port, BAUD=baud)
        proc = subprocess.Popen(
            ["powershell", "-NoProfile", "-Command", ps_cmd],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
        )
        state["proc"] = proc

        def _reader():
            try:
                for line in proc.stdout:
                    if stop_ev.is_set():
                        break
                    with lock:
                        if parser.feed_line(line):
                            state["dirty"] = True
            except Exception:
                pass

        threading.Thread(target=_reader, daemon=True).start()
        status_var.set(f"已连接 {sel_port} @ {baud}，串口通畅（按一下板卡 RST 复位键可触发上传最新图像）")

    root = tk.Tk()
    root.title(f"盘古 200 OV5640 实时串口看图 ({port} @ {baud})")
    ctrl = ttk.Frame(root, padding=6)
    ctrl.pack(fill=tk.X)
    ports = list_serial_ports()
    if port not in ports:
        ports.insert(0, port)
    port_var = tk.StringVar(value=port)
    status_var = tk.StringVar(value="初始化串口...")

    def _reconnect():
        p_sel = port_var.get().strip()
        if p_sel:
            _start_proc(p_sel)

    auto_loop_var = tk.BooleanVar(value=False)

    def _trigger_capture():
        if state["capturing"] or state["closing"]:
            return
        cdt_exe = r"D:\PDS_2025.2\PDS_2025.2-ads\bin\cdt_cfg.exe"
        tcl_file = "D:/FPGA/01_code/pds/prog_local.tcl"
        if not os.path.exists(cdt_exe) or not os.path.exists(tcl_file):
            status_var.set("未找到 cdt_cfg.exe 或 prog_local.tcl")
            return
        state["capturing"] = True
        state["capture_msg"] = "正在通过 JTAG 触发重拍 (~8秒)，请保持摄像头对准目标..."
        status_var.set(state["capture_msg"])

        def _worker():
            try:
                r = subprocess.run(
                    [cdt_exe, "-ip", "127.0.0.1", "-port", "65510", "-file", tcl_file],
                    capture_output=True,
                    text=True,
                    timeout=30,
                )
                if r.returncode != 0:
                    state["capture_msg"] = f"触发失败(请确认 PDS Downloader 65510 已启动): rc={r.returncode}"
                else:
                    state["capture_msg"] = "重拍触发成功，正在接收图像..."
            except Exception as exc:
                state["capture_msg"] = f"触发异常: {exc}"
            finally:
                state["capturing"] = False

        threading.Thread(target=_worker, daemon=True).start()

    def _toggle_ac():
        state["auto_contrast"] = not state["auto_contrast"]
        with lock:
            state["dirty"] = True

    def _save_snap():
        with lock:
            snap = render_canvas(parser, auto_contrast=state["auto_contrast"])
        snap_path = os.path.join(out_dir, f"live_snap_{int(time.time())}.png")
        cv2.imwrite(snap_path, snap)
        status_var.set(f"已保存截图: {snap_path}")

    def _close():
        state["closing"] = True
        auto_loop_var.set(False)
        _stop_proc()
        root.destroy()

    ttk.Label(ctrl, text="串口:").pack(side=tk.LEFT, padx=2)
    ttk.Combobox(ctrl, textvariable=port_var, values=ports, width=8, state="readonly").pack(side=tk.LEFT, padx=2)
    ttk.Button(ctrl, text="重连", command=_reconnect).pack(side=tk.LEFT, padx=4)
    ttk.Button(ctrl, text="[R] 抓拍新画面(8s)", command=_trigger_capture).pack(side=tk.LEFT, padx=4)
    ttk.Checkbutton(ctrl, text="自动连拍", variable=auto_loop_var).pack(side=tk.LEFT, padx=4)
    ttk.Button(ctrl, text="[A] 夜间增亮", command=_toggle_ac).pack(side=tk.LEFT, padx=4)
    ttk.Button(ctrl, text="[S] 保存截图", command=_save_snap).pack(side=tk.LEFT, padx=4)
    ttk.Button(ctrl, text="[Q] 退出释放", command=_close).pack(side=tk.LEFT, padx=4)
    ttk.Label(ctrl, textvariable=status_var).pack(side=tk.LEFT, padx=8)

    img_lbl = ttk.Label(root)
    img_lbl.pack(padx=6, pady=6)

    root.bind("<KeyPress-r>", lambda _e: _trigger_capture())
    root.bind("<KeyPress-R>", lambda _e: _trigger_capture())
    root.bind("<KeyPress-a>", lambda _e: _toggle_ac())
    root.bind("<KeyPress-A>", lambda _e: _toggle_ac())
    root.bind("<KeyPress-s>", lambda _e: _save_snap())
    root.bind("<KeyPress-S>", lambda _e: _save_snap())
    root.bind("<KeyPress-q>", lambda _e: _close())
    root.bind("<KeyPress-Q>", lambda _e: _close())
    root.bind("<Escape>", lambda _e: _close())
    root.protocol("WM_DELETE_WINDOW", _close)

    _start_proc(port)
    print(f"[uart_live_viewer] 实时看图窗口已启动 ({port} @ {baud})")

    def _tick():
        if state["closing"]:
            return
        proc = state["proc"]
        if proc is not None and proc.poll() is not None:
            err_msg = proc.stderr.read().strip()
            if "UnauthorizedAccessException" in err_msg:
                status_var.set(f"{port_var.get()} 被其他软件占用（请先关闭占用程序），再点【重连】")
            else:
                status_var.set(f"串口读取已结束: {err_msg or 'EOF'}")
            state["proc"] = None
        with lock:
            need_draw = state["dirty"]
            state["dirty"] = False
            if need_draw:
                canvas_bgr = render_canvas(parser, auto_contrast=state["auto_contrast"])
                updates = parser.frame_seq
        if need_draw:
            rgb = cv2.cvtColor(canvas_bgr, cv2.COLOR_BGR2RGB)
            tk_img = ImageTk.PhotoImage(Image.fromarray(rgb))
            img_lbl.configure(image=tk_img)
            img_lbl.image = tk_img
            if updates != state["last_seq_seen"]:
                state["last_seq_seen"] = updates
                state["last_thumb_time"] = time.time()
            if state["capturing"]:
                status_var.set(state["capture_msg"])
            elif state["capture_msg"]:
                status_var.set(state["capture_msg"])
                state["capture_msg"] = ""
            elif updates > 0:
                status_var.set(f"已显示第 {updates} 帧图像 (点【抓拍新画面】或勾选【自动连拍】实时刷新)")
        elif auto_loop_var.get() and not state["capturing"] and state["proc"] is not None:
            if (time.time() - state["last_thumb_time"]) > 3.5:
                state["last_thumb_time"] = time.time()
                _trigger_capture()
        root.after(60, _tick)

    _tick()
    root.mainloop()


def run_self_test(bin_path: str, out_dir: str):
    os.makedirs(out_dir, exist_ok=True)
    with open(bin_path, "rb") as f:
        lines = f.read().decode("latin1", errors="ignore").splitlines()
    parser = StreamFrameParser()
    updates = 0
    for ln in lines:
        if parser.feed_line(ln):
            updates += 1
    assert parser.cam1 is not None and parser.disp is not None, "Failed to parse CAM1 or DISP in replay"
    canvas = render_canvas(parser, auto_contrast=True)
    out_png = os.path.join(out_dir, "uart_live_enhanced.png")
    cv2.imwrite(out_png, canvas)
    print(
        f"[uart_live_viewer] self-test replay PASS: updates={updates}, PASS={parser.pass_cnt}, "
        f"FAIL={parser.fail_cnt}, saved enhanced preview -> {out_png} ({canvas.shape})"
    )


def main():
    p = argparse.ArgumentParser(description="OV5640 串口实时看图与画质增强上位机")
    p.add_argument("--port", default="COM9", help="串口号 (默认 COM9)")
    p.add_argument("--baud", type=int, default=115200, help="波特率 (默认 115200)")
    p.add_argument("--no-auto-contrast", action="store_true", help="关闭自动对比度拉伸")
    p.add_argument("--out-dir", default=os.path.join(os.path.dirname(__file__), "uart_out"))
    p.add_argument("--self-test", metavar="BIN_FILE", help="离线回放 .bin 文件做无弹窗自检")
    args = p.parse_args()

    if args.self_test:
        run_self_test(args.self_test, args.out_dir)
    else:
        run_live_serial(args.port, args.baud, args.out_dir, auto_contrast=not args.no_auto_contrast)


if __name__ == "__main__":
    main()
