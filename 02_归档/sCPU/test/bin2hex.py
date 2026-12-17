#!/usr/bin/env python3
"""将小端序平坦镜像转换为 $readmemh 使用的 32 位逐行十六进制文件。"""
import argparse
from pathlib import Path


NOP_WORD = b"\x13\x00\x00\x00"  # 0x00000013 (addi x0,x0,0) little-endian


def convert(src: Path, dst: Path, max_bytes: int = 32 * 1024,
            fill_bytes: int = 32 * 1024) -> int:
    """转换镜像；超出 IMEM 上限时报错，并用 NOP 填充到完整 IMEM 深度。

    填充到完整深度后，未使用地址也是安全的 NOP，且无需在 RTL 的 initial
    块中写大循环（综合工具对 initial 内循环有 2000 次上限）。
    """
    data = src.read_bytes()
    if not data:
        raise ValueError(f"输入镜像为空：{src}")
    padded_size = (len(data) + 3) & ~3
    if padded_size > max_bytes:
        raise ValueError(
            f"镜像需要 {padded_size} 字节，超过 IMEM 上限 {max_bytes} 字节；"
            "请检查链接布局或显式调整 --max-bytes。"
        )
    data += b"\x00" * (padded_size - len(data))
    if fill_bytes:
        fill_bytes = min(fill_bytes, max_bytes)
        if len(data) < fill_bytes:
            data += NOP_WORD * ((fill_bytes - len(data)) // 4)
    dst.parent.mkdir(parents=True, exist_ok=True)
    with dst.open("w", encoding="ascii", newline="\n") as out:
        for offset in range(0, len(data), 4):
            word = int.from_bytes(data[offset:offset + 4], byteorder="little")
            out.write(f"{word:08x}\n")
    return len(data)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_bin", type=Path, help="riscv-none-elf-objcopy 生成的二进制镜像")
    parser.add_argument("output_hex", type=Path, help="$readmemh 使用的逐行 32 位十六进制文件")
    parser.add_argument("--max-bytes", type=int, default=32 * 1024,
                        help="目标 IMEM 容量（字节），默认 32768")
    parser.add_argument("--fill-bytes", type=int, default=32 * 1024,
                        help="用 NOP 填充到该字节数（默认 32768）；设为 0 则不填充")
    args = parser.parse_args()
    try:
        size = convert(args.input_bin, args.output_hex,
                       args.max_bytes, args.fill_bytes)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(f"已生成 {args.output_hex}：{size} 字节，{size // 4} 个 32 位字")


if __name__ == "__main__":
    main()
