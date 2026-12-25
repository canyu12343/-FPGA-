"""Wire-level and negative status checks. Never open a device."""
import binascii
import contextlib
import hashlib
import io
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
from unittest.mock import patch

from test_depth_queue import ROOT, BENCH, run
HOST = ROOT/"software/host_pc"
PDS = ROOT/"hardware/pds_board_vga64"
BOARD = PDS/"contest_live_v9"
TOP = BOARD/"contest_board_v9.v"
sys.path.insert(0, str(HOST))
from status_osc9_v9 import Monitor, REPORT, unpack
import status_osc9_v9 as cli
import com9_verify_v9 as sync


def prepare(folder):
    lines = TOP.read_text(encoding="utf8").splitlines()
    exact = [line.strip() for line in lines if line.strip().startswith(
        ("assign led=", "wire [159:0] report="))]
    assert len(exact) == 2
    (folder/"board_status.vh").write_text("\n".join(exact)+"\n", encoding="ascii")


def parse_traffic(data):
    for chunk in (1, 2, 13, 20, 44, len(data)):
        state = Monitor()
        for i in range(0, len(data), chunk):
            state.feed(data[i:i+chunk], 0.020 + i/2000)
        result = state.summary(.16)
        s = result["counts"]
        assert result["consecutive"] == 12 and not s.get("sequence_breaks")
        assert result["current"]["pair"] == 8 and result["current"]["hdmi_error"]
        assert s["stale16_changes"] == s["lost32_changes"] == s["link_gate_changes"] == 1
        assert s["register_readback"] == 3 and s["preview_reports"] == s["link_gate_reports"] == 6
        assert s["hdmi_error_reports"] == 3 and s["pipeline_reports"] == 9
        assert not any(result[k] for k in ("has_crc","field_verified","transport_verified","image_readback"))
        assert state.summary(1)["current"] is None
    state = Monitor()
    state.feed(data[:40], .01)
    assert state.summary(.01)["current"] is None
    state.feed(data[40:60], .02)
    v = state.summary(.02)["current"]
    assert (v["pair"],v["stale16"],v["dline"],v["dt_cyc"],v["init_errors"]) == (
        0xffffffff, 65535, -110, -198468, ["register_readback"])
    assert abs(v["dt_ms"] + 198468/27000) < 1e-6
    state.feed(data[60:120], .04)
    v = state.summary(.04)["current"]
    assert not v["link_gate"] and v["preview"] and v["hdmi_init"] and v["pipeline"]
    assert v["lamps"] == "uncalibrated"
    state.feed(data[120:180], .06)
    assert state.summary(.06)["current"]["lamps"] == "yellow"
    state.feed(data[200:], .07)
    assert state.summary(.07)["current"] is None and state.counts["sequence_breaks"] == 1
    # A missing report or serial silence must not retain a trusted status.
    state.feed(data[:60], .7)
    assert state.summary(.7)["current"]["dline"] == -110
    state.feed(data[60:80], 1.1)
    assert state.summary(1.1)["current"] is None
    state = Monitor()
    reply = b"\xa5\x3b"+data[:20]
    crc = struct.pack("<H", binascii.crc_hqx(reply, 0xffff))
    state.feed(b"\xaa\x55\xd6\x03" + bytes(54) + b"\xa5\x38" + bytes(18) + reply + crc, .1)
    assert not state.counts["reports"] and state.counts["witness_replies"] == 1
    assert state.summary(.1)["current"] is None
    for led, err, dt, lines in ((8,8,0,0), (0x60,0,0,0), (5,0,0,0), (0,16,0,0),
                                (0,0,-1500,1), (0,0,450001,251), (0,0,1,3), (8,0,3500,2)):
        frame = REPORT.pack(b"\xa5\x39", led, err, 7, dt, lines, 0, 0)
        try:
            unpack(frame)
        except ValueError:
            pass
        else:
            raise AssertionError("corrupt status accepted")
        state.feed(frame, .2)
    assert state.counts["malformed"] == 8 and not state.counts["reports"]
    state.feed(data[1:60] + b"\xa5" + data[60:120], .25)
    assert state.summary(.25)["current"]["preview"]


def entrypoints(data):
    # Run with no site packages. Importing the Windows driver must not open COM.
    if sys.platform != "win32":
        return
    proc = subprocess.run([sys.executable, "-s", "-S", "-B", "-c",
        "import ctypes, sys, serial_win32 as w, com9_verify_v9, status_osc9_v9; "
        "assert ctypes.sizeof(w.DCB)==28 and ctypes.sizeof(w.COMMTIMEOUTS)==20; "
        "assert 'cv2' not in sys.modules and 'numpy' not in sys.modules"], cwd=HOST)
    assert proc.returncode == 0
    import serial_win32
    class Stub:
        closed = False
        def read(self, n):
            assert n >= len(data)
            return data
        def close(self):
            self.closed = True
    with tempfile.TemporaryDirectory(dir=ROOT/".sim_out/v9") as tmp:
        for mod, fresh in ((cli,False),(cli,True),(sync,False)):
            name = Path(tmp)/(mod.__name__+str(fresh))
            device = Stub()
            args = ["run", "--port", "COM9", "--seconds", "12", "--out", str(name)]
            with patch.object(serial_win32, "Win32Serial", return_value=device) as factory, \
                 patch.object(mod, "time") as clock, patch.object(sys, "argv", args), \
                 contextlib.redirect_stdout(io.StringIO()):
                clock.monotonic.side_effect = [0,1,11.98 if fresh else 1.1,12.1,12.11] if mod is cli else [0,1,12.1]
                rc = mod.main()
            assert device.closed and factory.call_count == 1 and (name/"capture.bin").read_bytes() == data
            summary = json.loads((name/"summary.json").read_text(encoding="utf8"))
            if mod is cli:
                if fresh:
                    assert rc == 0 and summary["current"]["hdmi_error"] and summary["notes"]
                else:
                    assert rc == 2 and summary["current"] is None
                assert summary["raw_sha256"] == hashlib.sha256(data).hexdigest()
            else:
                assert rc == 1 and not summary["passed"]  # OSC9 cannot qualify D603


if __name__=="__main__":
    top = "tb_status_osc9_v9"
    folder = run(top, [BENCH/(top+".sv"), BOARD/"latency_uart_v9.v",
                       PDS/"live_uart_dual/rtl/uart_tx_8n2.v"],
                 [TOP, HOST/"status_osc9_v9.py", HOST/"serial_win32.py", HOST/"com9_verify_v9.py",
                  BENCH/"test_depth_queue.py", Path(__file__)], init=prepare)
    data = (folder/"wire.bin").read_bytes()
    assert len(data) == 240
    parse_traffic(data)
    entrypoints(data)
    (folder/"status.txt").write_text("PASS\n")
    print("PASS isolated serial startup, A5 39 diagnostics, resync, stale and mismatched reports")
