#!/usr/bin/env python3
"""
udp_v5.py — OmniStereo-PG200 v5 千兆网 22B 头行切片协议与零错配帧重组器 (P2.2)

协议格式 (严格对齐 fpga_sys/udp_v5_framer.v):
  [0..1]   magic16  = 0x5655 (LE)
  [2]      ver8     = 5
  [3]      type8    = 0x01 LeftY8, 0x02 RightY8, 0x03 DispQ6, 0x04 Meta/Calib, 0x10 LUT
  [4..7]   frame32  = frame_id (uint32 LE)
  [8..9]   epoch16  = cfg_epoch (uint16 LE)
  [10..11] row16    = row_id (uint16 LE)
  [12..13] offset16 = byte_offset_in_row (uint16 LE)
  [14..15] len16    = payload_len (uint16 LE, <= 1280)
  [16..17] width16  = width (uint16 LE)
  [18..19] height16 = height (uint16 LE)
  [20]     frac8    = FRAC (4 or 6)
  [21]     flags8   = {is_fused, flip_hw, ae_locked, right_present, 4'd0}
  [22..22+len-1]    = payload
  [22+len..23+len]  = CRC-16/CCITT (poly 0x1021, init 0xFFFF, uint16 LE) over [0..22+len-1]
"""
import struct
import time
import numpy as np

MAGIC_V5 = 0x5655
VER_V5 = 5
HDR_FMT = "<HBBIIHHHHHBB"  # Wait: check exact byte count: H(2)+B(1)+B(1)+I(4)+H(2)+H(2)+H(2)+H(2)+H(2)+H(2)+B(1)+B(1) = 22 bytes!
HDR_STRUCT = struct.Struct("<HBBIHHHHHHBB")
assert HDR_STRUCT.size == 22, HDR_STRUCT.size

TYPE_LEFT_Y8  = 0x01
TYPE_RIGHT_Y8 = 0x02
TYPE_DISP_Q6  = 0x03
TYPE_META     = 0x04
TYPE_LUT      = 0x10

MAX_SLICE_BYTES = 1280
WIRE_OVERHEAD_PER_PKT = 90  # 22B app hdr + 2B CRC + 66B Eth/IP/UDP


def _build_crc16_table():
    tbl = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else ((c << 1) & 0xFFFF)
        tbl.append(c)
    return tuple(tbl)


_CRC_TBL = _build_crc16_table()


def crc16_ccitt(data: bytes) -> int:
    c = 0xFFFF
    tbl = _CRC_TBL
    for b in data:
        c = ((c << 8) & 0xFFFF) ^ tbl[((c >> 8) ^ b) & 0xFF]
    return c


def pack_slice_v5(
    msg_type: int,
    frame_id: int,
    cfg_epoch: int,
    row_id: int,
    offset: int,
    payload: bytes,
    width: int,
    height: int,
    frac: int = 6,
    flags: int = 0,
) -> bytes:
    plen = len(payload)
    if plen > MAX_SLICE_BYTES:
        raise ValueError(f"Slice payload {plen} exceeds MAX_SLICE_BYTES={MAX_SLICE_BYTES}")
    hdr = HDR_STRUCT.pack(
        MAGIC_V5, VER_V5, msg_type & 0xFF, frame_id & 0xFFFFFFFF,
        cfg_epoch & 0xFFFF, row_id & 0xFFFF, offset & 0xFFFF, plen & 0xFFFF,
        width & 0xFFFF, height & 0xFFFF, frac & 0xFF, flags & 0xFF,
    )
    body = hdr + payload
    crc = crc16_ccitt(body)
    return body + struct.pack("<H", crc)


def unpack_slice_v5(pkt: bytes):
    if len(pkt) < 24:
        return None, "short_packet"
    magic, ver, mtype, fid, ep, row, off, plen, w, h, frac, flags = HDR_STRUCT.unpack_from(pkt, 0)
    if magic != MAGIC_V5 or ver != VER_V5:
        return None, "bad_magic_or_ver"
    if len(pkt) != 22 + plen + 2:
        return None, "length_mismatch"
    rx_crc = struct.unpack_from("<H", pkt, 22 + plen)[0]
    if crc16_ccitt(pkt[: 22 + plen]) != rx_crc:
        return None, "crc_error"
    return {
        "type": mtype, "frame_id": fid, "cfg_epoch": ep,
        "row": row, "offset": off, "len": plen,
        "width": w, "height": h, "frac": frac, "flags": flags,
        "payload": pkt[22 : 22 + plen],
    }, None


def wire_bandwidth_mbps(width: int, height: int, left_fps: float, disp_fps: float, right_fps: float) -> float:
    """Exact Ethernet wire rate (Mbps) including 90 B/slice overhead."""
    def plane_bps(row_bytes: int, fps: float) -> float:
        if fps <= 0:
            return 0.0
        n_slices = (row_bytes + MAX_SLICE_BYTES - 1) // MAX_SLICE_BYTES
        bytes_per_row = row_bytes + n_slices * WIRE_OVERHEAD_PER_PKT
        return bytes_per_row * height * fps * 8.0 / 1e6

    return plane_bps(width, left_fps) + plane_bps(width * 2, disp_fps) + plane_bps(width, right_fps)


class FrameGroupAssemblerV5:
    """
    Strict (frame_id, cfg_epoch) frame-group assembler:
      - Tracks byte-range coverage bitmaps per plane (Left Y8, Disp Q6, optional Right Y8)
      - Rejects conflicting duplicate slices and stale/timeout incomplete groups
      - NEVER pairs a stale Right image with a newer Left image!
    """
    def __init__(self, timeout_s: float = 0.25):
        self.timeout_s = timeout_s
        self.slots = {}  # (frame_id, cfg_epoch) -> dict
        self.stats = {
            "rx_slices": 0, "crc_err": 0, "bounds_err": 0, "meta_mismatch": 0,
            "dup_conflict": 0, "dup_identical": 0,
            "groups_complete_ld": 0, "groups_complete_ldr": 0, "groups_dropped_timeout": 0,
        }

    def push_packet(self, pkt: bytes, now: float = None):
        now = time.monotonic() if now is None else now
        info, err = unpack_slice_v5(pkt)
        if err is not None:
            self.stats["crc_err"] += 1
            return None
        self.stats["rx_slices"] += 1

        # Purge ALL timed-out stale slots FIRST (including stale current key!)
        for k_old in [k for k, v in self.slots.items() if (now - v["t0"]) > self.timeout_s]:
            del self.slots[k_old]
            self.stats["groups_dropped_timeout"] += 1

        key = (info["frame_id"], info["cfg_epoch"])
        w, h = info["width"], info["height"]
        if w == 0 or h == 0 or info["len"] == 0 or info["len"] > MAX_SLICE_BYTES:
            self.stats["bounds_err"] += 1
            return None

        mt = info["type"]
        if mt not in (TYPE_LEFT_Y8, TYPE_RIGHT_Y8, TYPE_DISP_Q6):
            return None

        row_bytes = w * (2 if mt == TYPE_DISP_Q6 else 1)
        # Strict per-row bounds check: forbids row>=h or cross-row slice bleed (offset+len > row_bytes)!
        if info["row"] >= h or (info["offset"] + info["len"]) > row_bytes:
            self.stats["bounds_err"] += 1
            return None

        need_right = bool(info["flags"] & 0x10)
        slot = self.slots.get(key)
        if slot is None:
            slot = {
                "t0": now, "w": w, "h": h, "frac": info["frac"], "flags": info["flags"],
                "need_right": need_right,
                "planes": {},
            }
            self.slots[key] = slot
        else:
            # Strict dimension / format / flag consistency within same (frame_id, cfg_epoch)
            if (slot["w"] != w or slot["h"] != h or slot["frac"] != info["frac"] or
                    slot["need_right"] != need_right):
                self.stats["meta_mismatch"] += 1
                del self.slots[key]
                return None

        pl = slot["planes"].get(mt)
        if pl is None:
            pl = {
                "buf": bytearray(row_bytes * h),
                "cov": np.zeros(row_bytes * h, dtype=np.uint8),
                "total": row_bytes * h,
                "filled": 0,
            }
            slot["planes"][mt] = pl

        start = info["row"] * row_bytes + info["offset"]
        end = start + info["len"]
        existing = pl["cov"][start:end]
        if np.any(existing):
            # Verify overlapping bytes match strictly; reject any conflict (partial or full)
            pay = np.frombuffer(info["payload"], dtype=np.uint8)
            cur = np.frombuffer(pl["buf"][start:end], dtype=np.uint8)
            ov = existing != 0
            if not np.array_equal(cur[ov], pay[ov]):
                self.stats["dup_conflict"] += 1
                del self.slots[key]
                return None
            if np.all(ov):
                self.stats["dup_identical"] += 1
            else:
                # Write ONLY newly uncovered bytes in partial-overlap retransmit
                new_mask = ~ov
                cur_w = cur.copy()
                cur_w[new_mask] = pay[new_mask]
                pl["buf"][start:end] = cur_w.tobytes()
                pl["cov"][start:end] = 1
                pl["filled"] += int(np.sum(new_mask))
        else:
            pl["buf"][start:end] = info["payload"]
            pl["cov"][start:end] = 1
            pl["filled"] += info["len"]

        # Check completion
        p_l = slot["planes"].get(TYPE_LEFT_Y8)
        p_d = slot["planes"].get(TYPE_DISP_Q6)
        p_r = slot["planes"].get(TYPE_RIGHT_Y8)
        has_l = p_l is not None and p_l["filled"] == p_l["total"]
        has_d = p_d is not None and p_d["filled"] == p_d["total"]
        has_r = p_r is not None and p_r["filled"] == p_r["total"]

        if has_l and has_d and ((not slot["need_right"]) or has_r):
            del self.slots[key]
            out = {
                "frame_id": info["frame_id"],
                "cfg_epoch": info["cfg_epoch"],
                "width": w, "height": h, "frac": slot["frac"], "flags": slot["flags"],
                "left": np.frombuffer(p_l["buf"], dtype=np.uint8).reshape((h, w)).copy(),
                "disp_q": np.frombuffer(p_d["buf"], dtype=np.uint16).reshape((h, w)).copy(),
                "right": np.frombuffer(p_r["buf"], dtype=np.uint8).reshape((h, w)).copy() if has_r else None,
            }
            if has_r:
                self.stats["groups_complete_ldr"] += 1
            else:
                self.stats["groups_complete_ld"] += 1
            return out
        return None


def run_v6_negative_self_tests():
    """Strict unit & negative tests: valid L+R+Q6, cross-row bleed, dim mismatch, conflict, stale timeout."""
    asm = FrameGroupAssemblerV5(timeout_s=0.10)
    W, H = 64, 8
    l = np.arange(W * H, dtype=np.uint8).reshape((H, W))
    r = (l ^ 0x5A).astype(np.uint8)
    q = (l.astype(np.uint16) * 64)

    # 1) Valid complete group
    got = None
    for row in range(H):
        for p in (
            pack_slice_v5(TYPE_LEFT_Y8,  10, 1, row, 0, l[row].tobytes(), W, H, 6, 0x10),
            pack_slice_v5(TYPE_RIGHT_Y8, 10, 1, row, 0, r[row].tobytes(), W, H, 6, 0x10),
            pack_slice_v5(TYPE_DISP_Q6,  10, 1, row, 0, q[row].tobytes(), W, H, 6, 0x10),
        ):
            res = asm.push_packet(p, now=1.0)
            if res is not None:
                got = res
    assert got is not None and np.array_equal(got["left"], l) and np.array_equal(got["right"], r) and np.array_equal(got["disp_q"], q)

    # 2) Cross-row bleed attack (offset=60, len=8 on row_bytes=64 -> MUST reject!)
    p_bleed = pack_slice_v5(TYPE_LEFT_Y8, 11, 1, 0, 60, bytes(8), W, H, 6, 0x00)
    assert asm.push_packet(p_bleed, now=1.1) is None and asm.stats["bounds_err"] == 1

    # 3) Dimension/format mismatch within same frame_id -> MUST drop slot!
    asm.push_packet(pack_slice_v5(TYPE_LEFT_Y8, 12, 1, 0, 0, l[0].tobytes(), W, H, 6, 0x00), now=1.2)
    asm.push_packet(pack_slice_v5(TYPE_LEFT_Y8, 12, 1, 1, 0, l[1].tobytes(), W, H, 4, 0x00), now=1.21)
    assert asm.stats["meta_mismatch"] == 1 and (12, 1) not in asm.slots

    # 4) Conflicting duplicate slice -> MUST drop slot!
    asm.push_packet(pack_slice_v5(TYPE_LEFT_Y8, 13, 1, 0, 0, l[0].tobytes(), W, H, 6, 0x00), now=1.3)
    bad_row = bytes([b ^ 0xFF for b in l[0].tobytes()])
    asm.push_packet(pack_slice_v5(TYPE_LEFT_Y8, 13, 1, 0, 0, bad_row, W, H, 6, 0x00), now=1.31)
    assert asm.stats["dup_conflict"] == 1 and (13, 1) not in asm.slots

    # 5) Stale current-key timeout -> slot 14 started at t=2.0, trickle packet at t=2.2 > timeout_s=0.10 MUST purge old slot!
    asm.push_packet(pack_slice_v5(TYPE_LEFT_Y8, 14, 1, 0, 0, l[0].tobytes(), W, H, 6, 0x00), now=2.0)
    asm.push_packet(pack_slice_v5(TYPE_LEFT_Y8, 14, 1, 1, 0, l[1].tobytes(), W, H, 6, 0x00), now=2.2)
    assert asm.stats["groups_dropped_timeout"] >= 1
    print("PASS: udp_v5 hardened negative self-tests (bounds/meta/conflict/stale-key timeout) PASSED!")


if __name__ == "__main__":
    print(f"720p default (L+D@30, R@10): {wire_bandwidth_mbps(1280, 720, 30, 30, 10):.3f} Mbps")
    print(f"720p dual@20:                {wire_bandwidth_mbps(1280, 720, 20, 20, 20):.3f} Mbps")
    print(f"540p dual@30:                {wire_bandwidth_mbps(960,  540, 30, 30, 30):.3f} Mbps")
    run_v6_negative_self_tests()
