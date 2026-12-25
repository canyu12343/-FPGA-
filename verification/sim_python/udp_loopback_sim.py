#!/usr/bin/env python3
"""
udp_loopback_sim.py — 成员 C: 契约 3 千兆网 UDP 双向协议打包器与本机回环模拟源

契约 3 字节序与格式 (Little-Endian, MTU 载荷 <= 1472 B):
  [0..1]   MAGIC       = 0x55AA (字节 0xAA, 0x55)
  [2]      MSG_TYPE    = 0x01/0x02/0x03/0x04/0x05/0x10/0x90
  [3]      FRAME_ID    = 0..255
  [4..5]   ROW_ID      = uint16
  [6..7]   PAYLOAD_LEN = uint16
  [8..N]   PAYLOAD     = 可变长字节
  [N+1..N+2] CRC16     = uint16 CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF) 覆盖 [0..N]

包含:
  - 协议编码/解码器 `encode_packet` / `decode_packet`
  - 合成旋转方盒 + 桌面 + 异形体真值深度帧生成器 (用于无板卡时测试 `software/host_pc/workstation_3d.py`)
  - `--self-test`: 检验 CRC16/打包解包、生成 `verification/sim_python/vectors/udp_pkt_gold.hex` 供 Verilog 对拍，
    并完成真实 UDP loopback socket 发送与接收校验。
"""

import argparse
import binascii
import os
import socket
import struct
import threading
import time
import numpy as np


MAGIC = 0x55AA
MAGIC_V2 = 0x5642  # "VB" Protocol v2 (22B header + CRC16, <=1280B pixel chunk, 720p30 MTU-safe!)
PROTO_V2_VER = 2

MSG_LEFT_RAW = 0x01
MSG_RIGHT_RECT = 0x02
MSG_LEFT_RECT = 0x03
MSG_DEPTH_Q4 = 0x04
MSG_OBS_LOC = 0x05
MSG_RIGHT_RAW = 0x06
MSG_MULTI_OBJ = 0x07
MSG_MODE_DESC = 0x08
MSG_LUT_CHUNK = 0x10
MSG_LUT_ACK = 0x90

HEADER_FMT = "<HBBHH"
HEADER_SIZE = struct.calcsize(HEADER_FMT)  # 8 bytes (v1 兼容)
HEADER_V2_FMT = "<HBBHHIHHHHH"
HEADER_V2_SIZE = struct.calcsize(HEADER_V2_FMT)  # 22 bytes (v2 完整分片/版本协议)
V2_MAX_CHUNK_BYTES = 1280
OBS_LOC_FMT = "<5H6BB3s4H3i4H"  # 48 bytes
LUT_ACK_V2_FMT = "<BBHII"       # 12 bytes: status(1=REC,2=APPLIED,3=ERR), rsv, calib_id, effective_fid, lut_crc32
MULTI_OBJ_SLOT_FMT = "<BBH4HI3i"  # 28 bytes/obj: id, valid, conf, x0,y0,x1,y1, area, X,Y,Z (mm)


def crc16_ccitt_false(data: bytes) -> int:
    """C 级加速 CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, ~415 MB/s, 123456789 -> 0x29B1)."""
    return binascii.crc_hqx(data, 0xFFFF) & 0xFFFF


def encode_packet(msg_type: int, frame_id: int, row_id: int, payload: bytes) -> bytes:
    assert len(payload) <= 1462, f"Payload exceeds MTU safe budget: {len(payload)}"
    hdr = struct.pack(HEADER_FMT, MAGIC, msg_type & 0xFF, frame_id & 0xFF, row_id & 0xFFFF, len(payload))
    body = hdr + payload
    crc = crc16_ccitt_false(body)
    return body + struct.pack("<H", crc)


def encode_packet_v2(
    msg_type: int,
    fid: int,
    row_id: int,
    payload: bytes,
    *,
    epoch: int = 1,
    calib_id: int = 1,
    byte_offset: int = 0,
    row_bytes: int = 0,
    flags: int = 0,
) -> bytes:
    """契约 3 v2 分片安全打包器 (22B 头 + <=1280B 净荷 + 2B CRC16, 彻底解决 720p 2560B 超 MTU 断言)."""
    assert len(payload) <= V2_MAX_CHUNK_BYTES, f"v2 chunk exceeds {V2_MAX_CHUNK_BYTES}B: {len(payload)}"
    rb = row_bytes if row_bytes > 0 else len(payload)
    hdr = struct.pack(
        HEADER_V2_FMT,
        MAGIC_V2,
        PROTO_V2_VER,
        msg_type & 0xFF,
        epoch & 0xFFFF,
        calib_id & 0xFFFF,
        fid & 0xFFFFFFFF,
        row_id & 0xFFFF,
        byte_offset & 0xFFFF,
        len(payload) & 0xFFFF,
        rb & 0xFFFF,
        flags & 0xFFFF,
    )
    body = hdr + payload
    return body + struct.pack("<H", crc16_ccitt_false(body))


def encode_row_v2(
    msg_type: int,
    fid: int,
    row_id: int,
    row_data: bytes,
    *,
    epoch: int = 1,
    calib_id: int = 1,
    flags: int = 0,
):
    """自动将任意宽度图像行 (含 720p 16bit 2560B) 切片为 <=1280B 的 v2 UDP 包列表."""
    pkts = []
    rb = len(row_data)
    for off in range(0, rb, V2_MAX_CHUNK_BYTES):
        chunk = row_data[off : off + V2_MAX_CHUNK_BYTES]
        pkts.append(
            encode_packet_v2(
                msg_type, fid, row_id, chunk,
                epoch=epoch, calib_id=calib_id, byte_offset=off, row_bytes=rb, flags=flags,
            )
        )
    return pkts


def decode_packet(pkt: bytes):
    """同时支持契约 3 v1 (0x55AA, 8B头) 与 v2 (0x5642, 22B头分片协议) 自动识别与 CRC 校验."""
    if len(pkt) < HEADER_SIZE + 2:
        return None, "Packet too short"
    magic = struct.unpack_from("<H", pkt, 0)[0]
    if magic == MAGIC_V2:
        if len(pkt) < HEADER_V2_SIZE + 2:
            return None, "v2 packet too short"
        (
            _, ver, msg_type, epoch, calib_id, fid,
            row_id, byte_offset, plen, row_bytes, flags,
        ) = struct.unpack_from(HEADER_V2_FMT, pkt, 0)
        if ver != PROTO_V2_VER:
            return None, f"Unsupported v2 version {ver}"
        expected_len = HEADER_V2_SIZE + plen + 2
        if len(pkt) != expected_len:
            return None, f"v2 length mismatch: got {len(pkt)}, expected {expected_len}"
        calc_crc = crc16_ccitt_false(pkt[:-2])
        rx_crc = struct.unpack_from("<H", pkt, len(pkt) - 2)[0]
        if calc_crc != rx_crc:
            return None, f"CRC mismatch: calc=0x{calc_crc:04x} rx=0x{rx_crc:04x}"
        return {
            "version": 2,
            "msg_type": msg_type,
            "epoch": epoch,
            "calib_id": calib_id,
            "frame_id": fid,
            "row_id": row_id,
            "byte_offset": byte_offset,
            "row_bytes": row_bytes,
            "flags": flags,
            "payload": pkt[HEADER_V2_SIZE:-2],
        }, None

    if magic != MAGIC:
        return None, f"Bad magic 0x{magic:04x}"
    _, msg_type, frame_id, row_id, plen = struct.unpack(HEADER_FMT, pkt[:HEADER_SIZE])
    expected_len = HEADER_SIZE + plen + 2
    if len(pkt) != expected_len:
        return None, f"Length mismatch: got {len(pkt)}, expected {expected_len}"
    calc_crc = crc16_ccitt_false(pkt[:-2])
    rx_crc = struct.unpack("<H", pkt[-2:])[0]
    if calc_crc != rx_crc:
        return None, f"CRC mismatch: calc=0x{calc_crc:04x} rx=0x{rx_crc:04x}"
    return {
        "version": 1,
        "msg_type": msg_type,
        "epoch": 0,
        "calib_id": 0,
        "frame_id": frame_id,
        "row_id": row_id,
        "byte_offset": 0,
        "row_bytes": plen,
        "flags": 0,
        "payload": pkt[HEADER_SIZE:-2],
    }, None


def pack_multi_obj_payload(objects) -> bytes:
    """打包 TOP-4 硬件多目标完整 3D 状态 (4 * 28 = 112 B)."""
    out = bytearray()
    for i in range(4):
        if i < len(objects) and objects[i] is not None:
            o = objects[i]
            bx = o.get("bbox_xyxy", [0, 0, 0, 0])
            c = o.get("centroid_mm", [0, 0, 0])
            out += struct.pack(
                MULTI_OBJ_SLOT_FMT,
                int(o.get("id", i + 1)) & 0xFF,
                1 if o.get("valid", True) else 0,
                int(o.get("confidence", 100)) & 0xFFFF,
                int(bx[0]) & 0xFFFF, int(bx[1]) & 0xFFFF, int(bx[2]) & 0xFFFF, int(bx[3]) & 0xFFFF,
                int(o.get("area", 0)) & 0xFFFFFFFF,
                int(c[0]), int(c[1]), int(c[2]),
            )
        else:
            out += struct.pack(MULTI_OBJ_SLOT_FMT, i + 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    return bytes(out)


def unpack_multi_obj_payload(payload: bytes):
    slot_sz = struct.calcsize(MULTI_OBJ_SLOT_FMT)
    res = []
    for i in range(min(4, len(payload) // slot_sz)):
        oid, valid, conf, x0, y0, x1, y1, area, xm, ym, zm = struct.unpack_from(MULTI_OBJ_SLOT_FMT, payload, i * slot_sz)
        if valid:
            res.append({
                "id": oid, "valid": True, "confidence": conf,
                "bbox_xyxy": [x0, y0, x1, y1], "area": area,
                "centroid_mm": [xm, ym, zm],
            })
    return res


def pack_lut_ack_v2(status: int, calib_id: int, effective_fid: int, lut_crc32: int) -> bytes:
    return struct.pack(LUT_ACK_V2_FMT, status & 0xFF, 0, calib_id & 0xFFFF, effective_fid & 0xFFFFFFFF, lut_crc32 & 0xFFFFFFFF)


def unpack_lut_ack_v2(payload: bytes):
    st, _, cid, efid, crc32 = struct.unpack_from(LUT_ACK_V2_FMT, payload, 0)
    names = {1: "RECEIVED", 2: "APPLIED", 3: "ERROR"}
    return {"status": names.get(st, "UNKNOWN"), "status_code": st, "calib_id": cid, "effective_fid": efid, "lut_crc32": crc32}


def pack_obs_loc_payload(
    sector_disp_q4,
    sector_alert,
    global_alert: int,
    bbox_valid: int,
    bbox_xyxy,
    centroid_mm,
    invalid_pct_x100: int = 120,
    fps_x10: int = 300,
    sync_err_lines: int = 0,
) -> bytes:
    assert len(sector_disp_q4) == 5 and len(sector_alert) == 5
    return struct.pack(
        OBS_LOC_FMT,
        *[int(x) & 0xFFFF for x in sector_disp_q4],
        *[int(x) & 0xFF for x in sector_alert],
        int(global_alert) & 0xFF,
        int(bbox_valid) & 0xFF,
        b"\x00\x00\x00",
        int(bbox_xyxy[0]),
        int(bbox_xyxy[1]),
        int(bbox_xyxy[2]),
        int(bbox_xyxy[3]),
        int(centroid_mm[0]),
        int(centroid_mm[1]),
        int(centroid_mm[2]),
        int(invalid_pct_x100),
        int(fps_x10),
        int(sync_err_lines),
        0,
    )


def unpack_obs_loc_payload(payload: bytes):
    assert len(payload) == 48, f"Expected 48B MSG_OBS_LOC, got {len(payload)}"
    vals = struct.unpack(OBS_LOC_FMT, payload)
    return {
        "sector_disp_q4": list(vals[0:5]),
        "sector_alert": list(vals[5:10]),
        "global_alert": vals[10],
        "bbox_valid": vals[11],
        "bbox_xyxy": list(vals[13:17]),
        "centroid_mm": list(vals[17:20]),
        "invalid_pct": vals[20] / 100.0,
        "fps": vals[21] / 10.0,
        "sync_err_lines": vals[22],
    }


def make_synthetic_depth_frame(w: int = 320, h: int = 240, yaw_deg: float = 32.0, irregular: bool = False):
    """
    生成带桌面 + 倾斜旋转箱体(或异形堆叠包裹)的合成相机深度帧与左图, 返回 (left_gray, disp_q4, fx, fy, cx, cy, baseline_mm, gt_dims_mm).
    设定 Z_table = 1200 mm (桌面平面稍前倾), 物体放置于桌面上方, 相机焦距 fx=fy=320, baseline=60mm.
    """
    fx = fy = 320.0
    cx, cy = w / 2.0, h / 2.0
    baseline_mm = 60.0

    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    # 相机俯视水平桌面 (物流/桌面测量标准机位俯角 65 deg): 桌面向上法向量指向相机原点 (0,0,0) 一侧
    pitch = np.deg2rad(65.0)
    up_t = np.array([0.0, -np.cos(pitch), -np.sin(pitch)])
    ex_t = np.array([1.0, 0.0, 0.0])
    ey_t = np.array([0.0, -np.sin(pitch), np.cos(pitch)])
    p0 = np.array([0.0, 0.0, 1000.0])

    ny, nz = up_t[1], up_t[2]
    d0 = float(np.dot(up_t, p0))  # up_t . P = d0
    rx_cam = (xx - cx) / fx
    ry_cam = (yy - cy) / fy
    denom = ny * ry_cam + nz
    z_map = np.where(denom < -0.05, d0 / denom, 2500.0)
    z_map = np.clip(z_map, 350.0, 3000.0)

    p_cam_x = rx_cam * z_map
    p_cam_y = ry_cam * z_map
    p_cam_z = z_map
    rel_x = p_cam_x - p0[0]
    rel_y = p_cam_y - p0[1]
    rel_z = p_cam_z - p0[2]
    # 桌面坐标 (u, v)
    u_tab = rel_x * ex_t[0] + rel_y * ex_t[1] + rel_z * ex_t[2]
    v_tab = rel_x * ey_t[0] + rel_y * ey_t[1] + rel_z * ey_t[2]

    left = np.full((h, w), 110, dtype=np.uint8)
    # 桌面格子微弱纹理
    checker = (((np.floor(u_tab / 40.0) + np.floor(v_tab / 40.0)).astype(np.int32)) & 1) * 18
    left = (left + checker).astype(np.uint8)

    if not irregular:
        # 规则旋转箱体: 长 L=220mm, 宽 W=140mm, 高 H=95mm, 水平旋转 yaw_deg
        box_L, box_W, box_H = 220.0, 140.0, 95.0
        th = np.deg2rad(yaw_deg)
        ct, st = np.cos(th), np.sin(th)
        # 在桌面投影盒子底面、顶面与侧面 (z-buffer 正向射线交点简化: 解析射线与旋转长方体求交)
        # 射线原点 O=(0,0,0), 方向 D=(rx, ry, 1); 变换到盒子局部坐标系 (中心在 p0 + box_H/2 * up_t)
        box_center = p0 + (box_H * 0.5) * up_t
        # 盒子三轴在相机坐标系下: ax = cos*ex + sin*ey, ay = -sin*ex + cos*ey, az = up_t
        ax = ct * ex_t + st * ey_t
        ay = -st * ex_t + ct * ey_t
        az = up_t
        R_box = np.stack([ax, ay, az], axis=1)  # 3x3, columns are box axes

        # 向量化 Slab 求交: 射线 P(t) = t * D_box, origin O_box = -R_box^T * box_center
        o_box = -(R_box.T @ box_center)
        half = np.array([box_L * 0.5, box_W * 0.5, box_H * 0.5])
        dirs_cam = np.stack([rx_cam, ry_cam, np.ones_like(rx_cam)], axis=-1)  # (h,w,3)
        dirs_box = dirs_cam @ R_box  # (h,w,3)

        tmin = np.full((h, w), 0.0, dtype=np.float64)
        tmax = np.full((h, w), 1e9, dtype=np.float64)
        for k in range(3):
            dk = dirs_box[:, :, k]
            ok = o_box[k]
            safe_d = np.where(np.abs(dk) > 1e-8, dk, 1e-8)
            t1 = (-half[k] - ok) / safe_d
            t2 = (half[k] - ok) / safe_d
            tmin = np.maximum(tmin, np.minimum(t1, t2))
            tmax = np.minimum(tmax, np.maximum(t1, t2))
            par = np.abs(dk) <= 1e-8
            if np.any(par & ((ok < -half[k]) | (ok > half[k]))):
                tmax[par & ((ok < -half[k]) | (ok > half[k]))] = -1.0

        hit = (tmax >= tmin) & (tmin > 0) & (tmin < z_map)
        z_map[hit] = tmin[hit]
        left[hit] = 205
        gt_info = {"type": "box", "L_mm": box_L, "W_mm": box_W, "H_mm": box_H, "volume_cm3": (box_L * box_W * box_H) / 1000.0}
    else:
        # 异形穹顶包裹: 底面积圆形 R=110mm, 最大高度 H=90mm, 解析二次方程精确求每条射线与抛物面第一交点
        R_dom = 110.0
        H_dom = 90.0
        dirs_cam = np.stack([rx_cam, ry_cam, np.ones_like(rx_cam)], axis=-1)
        au = dirs_cam @ ex_t
        av = dirs_cam @ ey_t
        as_ = dirs_cam @ up_t
        bu = -float(np.dot(p0, ex_t))
        bv = -float(np.dot(p0, ey_t))
        bs = -float(np.dot(p0, up_t))

        # 方程: (H/R^2)*(u(z)^2 + v(z)^2) + s(z) - H = 0  ==>  A*z^2 + B*z + C = 0
        k = H_dom / (R_dom * R_dom)
        A = k * (au * au + av * av)
        B = 2.0 * k * (au * bu + av * bv) + as_
        C = k * (bu * bu + bv * bv) + bs - H_dom
        disc = B * B - 4.0 * A * C
        has_hit = disc >= 0.0
        sqrt_disc = np.sqrt(np.maximum(disc, 0.0))
        safe_A = np.where(A > 1e-12, A, 1e-12)
        z1 = (-B - sqrt_disc) / (2.0 * safe_A)
        z2 = (-B + sqrt_disc) / (2.0 * safe_A)
        # 取靠近相机的最小正根，且要求高度 >= 0 (即 u^2+v^2 <= R^2)
        z_cand = np.where(z1 > 100.0, z1, z2)
        u_hit = au * z_cand + bu
        v_hit = av * z_cand + bv
        in_dom = has_hit & (z_cand > 100.0) & (z_cand < z_map) & ((u_hit * u_hit + v_hit * v_hit) <= R_dom * R_dom)
        z_map[in_dom] = z_cand[in_dom]
        left[in_dom] = 190
        # 抛物面 V = 0.5 * pi * R^2 * H
        vol_true_cm3 = 0.5 * np.pi * (R_dom ** 2) * H_dom / 1000.0
        gt_info = {"type": "dome", "R_mm": R_dom, "H_mm": H_dom, "volume_cm3": float(vol_true_cm3)}

    # 转 U7.4 定点视差: d = fx * baseline / Z
    disp_f = (fx * baseline_mm) / z_map
    disp_q4 = np.clip(np.rint(disp_f * 16.0), 0, (127 << 4) + 15).astype(np.uint16)
    return left, disp_q4, fx, fy, cx, cy, baseline_mm, gt_info


def export_udp_test_vector(out_dir: str):
    """导出 1 个确定性契约 3 包 (MSG_OBS_LOC) 与其期望字节/CRC 供 hardware/fpga_sys/tb_udp_packet_framer.v 对拍."""
    os.makedirs(out_dir, exist_ok=True)
    payload = pack_obs_loc_payload(
        sector_disp_q4=[320, 480, 640, 280, 200],
        sector_alert=[0, 1, 2, 0, 0],
        global_alert=2,
        bbox_valid=1,
        bbox_xyxy=[100, 80, 220, 190],
        centroid_mm=[15, -20, 850],
        invalid_pct_x100=345,
        fps_x10=300,
        sync_err_lines=0,
    )
    pkt = encode_packet(MSG_OBS_LOC, frame_id=0x2A, row_id=0, payload=payload)
    with open(os.path.join(out_dir, "udp_pkt_gold.hex"), "w") as f:
        for b in pkt:
            f.write(f"{b:02x}\n")
    return len(pkt), struct.unpack("<H", pkt[-2:])[0]


def run_udp_stream(host: str = "127.0.0.1", port: int = 5005, frames: int = 10, fps: int = 15):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    w, h = 320, 240
    for fid in range(frames):
        yaw = 15.0 + fid * 5.0
        left, disp_q4, *_ = make_synthetic_depth_frame(w, h, yaw_deg=yaw, irregular=(fid % 2 == 1))
        for y in range(h):
            sock.sendto(encode_packet(MSG_LEFT_RECT, fid & 0xFF, y, left[y].tobytes()), (host, port))
            sock.sendto(encode_packet(MSG_DEPTH_Q4, fid & 0xFF, y, disp_q4[y].astype("<u2").tobytes()), (host, port))
        obs = pack_obs_loc_payload([200, 350, 520, 310, 180], [0, 1, 2, 0, 0], 2, 1, [90, 60, 230, 180], [0, 0, 920])
        sock.sendto(encode_packet(MSG_OBS_LOC, fid & 0xFF, 0, obs), (host, port))
        time.sleep(1.0 / max(1, fps))
    sock.close()


def main():
    parser = argparse.ArgumentParser(description="契约 3 UDP 双向通信协议模拟与自检")
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--stream", action="store_true", help="向指定 host:port 持续发送模拟帧")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5005)
    parser.add_argument("--frames", type=int, default=10)
    parser.add_argument("--vectors-dir", default=os.path.join(os.path.dirname(__file__), "vectors"))
    args = parser.parse_args()

    if args.self_test:
        # 1. CRC16 标准向量检验 ("123456789" -> 0x29B1)
        std_crc = crc16_ccitt_false(b"123456789")
        assert std_crc == 0x29B1, f"CRC-16/CCITT-FALSE failed standard check: 0x{std_crc:04x}"

        # 2. 本地 UDP loopback 收发完整 1 帧 (320x240 左图 + 16-bit 深度 + 3D避障)
        rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        rx_sock.bind(("127.0.0.1", 0))
        rx_sock.settimeout(3.0)
        port = rx_sock.getsockname()[1]

        left, disp_q4, *_, gt = make_synthetic_depth_frame(320, 240, yaw_deg=35.0)
        obs = pack_obs_loc_payload([200, 350, 520, 310, 180], [0, 1, 2, 0, 0], 2, 1, [90, 60, 230, 180], [0, 0, 920])

        def _send_frame():
            tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            for y in range(240):
                tx_sock.sendto(encode_packet(MSG_LEFT_RECT, 7, y, left[y].tobytes()), ("127.0.0.1", port))
                tx_sock.sendto(encode_packet(MSG_DEPTH_Q4, 7, y, disp_q4[y].astype("<u2").tobytes()), ("127.0.0.1", port))
            tx_sock.sendto(encode_packet(MSG_OBS_LOC, 7, 0, obs), ("127.0.0.1", port))
            tx_sock.close()

        t = threading.Thread(target=_send_frame, daemon=True)
        t.start()

        rx_left = np.zeros((240, 320), dtype=np.uint8)
        rx_disp = np.zeros((240, 320), dtype=np.uint16)
        rx_obs = None
        total_pkts = 240 * 2 + 1
        for _ in range(total_pkts):
            data, _ = rx_sock.recvfrom(2048)
            pkt, err = decode_packet(data)
            assert err is None, err
            if pkt["msg_type"] == MSG_LEFT_RECT:
                rx_left[pkt["row_id"]] = np.frombuffer(pkt["payload"], dtype=np.uint8)
            elif pkt["msg_type"] == MSG_DEPTH_Q4:
                rx_disp[pkt["row_id"]] = np.frombuffer(pkt["payload"], dtype="<u2")
            elif pkt["msg_type"] == MSG_OBS_LOC:
                rx_obs = unpack_obs_loc_payload(pkt["payload"])

        t.join(timeout=2.0)
        assert np.array_equal(rx_left, left)
        assert np.array_equal(rx_disp, disp_q4)
        assert rx_obs["global_alert"] == 2 and rx_obs["centroid_mm"][2] == 920
        rx_sock.close()

        pkt_len, pkt_crc = export_udp_test_vector(args.vectors_dir)
        print(
            f"[udp_loopback_sim] CRC16('123456789')=0x{std_crc:04X}, "
            f"UDP 回环 {total_pkts} 包校验 100% 匹配 (gt={gt}), "
            f"已导出 Verilog 黄金包 ({pkt_len}B, CRC=0x{pkt_crc:04X}) -> {args.vectors_dir}"
        )
        print("[udp_loopback_sim] PASS")
    elif args.stream:
        run_udp_stream(args.host, args.port, args.frames)
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
