#!/usr/bin/env python3
"""Standalone single-process DLL builder for V21 floor_kernel.

Usage (from repository root D:\\FPGA):
    python -B -X utf8 verification/v21_verify/floor_kernel/build.py
"""
from __future__ import annotations

import ctypes
import json
import os
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path

_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from software.host_pc.geometry_v11.v21.floor_kernel._abi import (  # noqa: E402
    BUILD_DIR,
    DLL_NAME,
    DLL_PATH,
    EXPECTED_ABI_VERSION,
    EXPECTED_DLL_RELPATH,
    EXPECTED_POINTER_BITS,
    KERNEL_DIR,
    MANIFEST_NAME,
    MANIFEST_PATH,
    MAX_ARTIFACT_BYTES,
    MAX_DLL_BYTES,
    MAX_SOURCE_BYTES,
    REPO_ROOT,
    compute_sources_digests,
    is_reparse_or_symlink,
    sha256_file,
    verify_pe64_dll_bytes,
)

COMPILER_FLAGS = [
    "-std=c++17",
    "-O3",
    "-mno-fma",
    "-ffp-contract=off",
    "-fno-fast-math",
    "-fno-unsafe-math-optimizations",
    "-fno-associative-math",
    "-fno-reciprocal-math",
    "-fno-exceptions",
    "-fno-rtti",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-shared",
    "-static-libgcc",
    "-static-libstdc++",
]

MIN_AVAIL_RAM_GIB = 0.5


def _set_low_priority() -> None:
    if sys.platform != "win32":
        return
    try:
        kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        kernel32.GetCurrentProcess.restype = ctypes.c_void_p
        kernel32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        kernel32.SetPriorityClass.restype = ctypes.c_int
        handle = kernel32.GetCurrentProcess()
        # BELOW_NORMAL_PRIORITY_CLASS = 0x00004000
        kernel32.SetPriorityClass(handle, 0x00004000)
    except OSError:
        pass


def _available_ram_gib() -> float:
    if sys.platform != "win32":
        return 0.0

    class MEMORYSTATUSEX(ctypes.Structure):
        _fields_ = [
            ("dwLength", ctypes.c_uint32),
            ("dwMemoryLoad", ctypes.c_uint32),
            ("ullTotalPhys", ctypes.c_uint64),
            ("ullAvailPhys", ctypes.c_uint64),
            ("ullTotalPageFile", ctypes.c_uint64),
            ("ullAvailPageFile", ctypes.c_uint64),
            ("ullTotalVirtual", ctypes.c_uint64),
            ("ullAvailVirtual", ctypes.c_uint64),
            ("ullAvailExtendedVirtual", ctypes.c_uint64),
        ]

    stat = MEMORYSTATUSEX()
    stat.dwLength = ctypes.sizeof(stat)
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    if not kernel32.GlobalMemoryStatusEx(ctypes.byref(stat)):
        return 0.0
    return stat.ullAvailPhys / (1024.0**3)


def _total_dir_bytes(directory: Path) -> int:
    total = 0
    if not directory.exists():
        return 0
    for item in directory.rglob("*"):
        if item.is_file():
            total += item.stat().st_size
    return total


def _run_no_shell(cmd: list[str], env: dict[str, str]) -> subprocess.CompletedProcess[str]:
    creationflags = getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0)
    return subprocess.run(
        cmd,
        cwd=str(REPO_ROOT),
        env=env,
        shell=False,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        creationflags=creationflags,
        check=False,
    )


def main() -> int:
    if len(sys.argv) != 1:
        print(
            "Error: build.py accepts no command-line arguments (fixed build output path).",
            file=sys.stderr,
        )
        return 2

    if sys.platform != "win32" or struct.calcsize("P") * 8 != EXPECTED_POINTER_BITS:
        raise RuntimeError("build.py requires 64-bit Windows Python")

    _set_low_priority()
    avail_gib = _available_ram_gib()
    if avail_gib > 0.0 and avail_gib < MIN_AVAIL_RAM_GIB:
        raise RuntimeError(
            f"Available RAM {avail_gib:.2f} GiB < required {MIN_AVAIL_RAM_GIB:.2f} GiB"
        )

    src_bytes = _total_dir_bytes(KERNEL_DIR)
    if src_bytes >= MAX_SOURCE_BYTES:
        raise RuntimeError(
            f"Source directory size {src_bytes} bytes >= limit {MAX_SOURCE_BYTES} bytes"
        )

    gxx = shutil.which("g++")
    if not gxx:
        raise RuntimeError("Local MinGW g++ not found in PATH")

    if BUILD_DIR.exists() and (is_reparse_or_symlink(BUILD_DIR) or BUILD_DIR.resolve() != BUILD_DIR):
        raise RuntimeError("Refusing redirected floor_kernel build directory")
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    if is_reparse_or_symlink(BUILD_DIR) or BUILD_DIR.resolve() != BUILD_DIR:
        raise RuntimeError("Refusing redirected floor_kernel build directory")
    for p in (DLL_PATH, MANIFEST_PATH):
        if p.exists() and (is_reparse_or_symlink(p) or p.resolve() != p):
            raise RuntimeError(f"Refusing redirected build output: {p}")

    # Redirect compiler temporary files strictly inside BUILD_DIR.
    env = os.environ.copy()
    env["TMP"] = str(BUILD_DIR)
    env["TEMP"] = str(BUILD_DIR)

    ver_proc = _run_no_shell([gxx, "--version"], env)
    if ver_proc.returncode != 0:
        raise RuntimeError(f"g++ --version failed: {ver_proc.stderr.strip()}")
    compiler_line = (ver_proc.stdout.splitlines() or ["unknown"])[0].strip()

    src_per_file, src_combined = compute_sources_digests(KERNEL_DIR)
    cpp_path = KERNEL_DIR / "floor_kernel.cpp"
    tmp_dll_path = BUILD_DIR / f".{DLL_NAME}.tmp"

    cmd = [gxx, *COMPILER_FLAGS, str(cpp_path), "-o", str(tmp_dll_path)]
    t0 = time.perf_counter()
    proc = _run_no_shell(cmd, env)
    elapsed = time.perf_counter() - t0

    if proc.returncode != 0:
        if tmp_dll_path.exists():
            tmp_dll_path.unlink()
        print("[build] g++ compilation failed:", file=sys.stderr)
        if proc.stdout:
            print(proc.stdout, file=sys.stderr)
        if proc.stderr:
            print(proc.stderr, file=sys.stderr)
        return proc.returncode

    if not tmp_dll_path.is_file():
        raise RuntimeError(f"Expected temporary DLL was not created: {tmp_dll_path}")

    dll_sha256, dll_size, dll_bytes = sha256_file(tmp_dll_path, max_bytes=MAX_DLL_BYTES)
    verify_pe64_dll_bytes(dll_bytes, tmp_dll_path)

    os.replace(tmp_dll_path, DLL_PATH)

    manifest = {
        "abi_version": EXPECTED_ABI_VERSION,
        "pointer_bits": EXPECTED_POINTER_BITS,
        "dll_name": DLL_NAME,
        "dll_relpath": EXPECTED_DLL_RELPATH,
        "dll_sha256": dll_sha256,
        "dll_size": dll_size,
        "sources": src_per_file,
        "sources_digest": src_combined,
        "compiler_path": gxx,
        "compiler_version": compiler_line,
        "flags": list(COMPILER_FLAGS),
    }
    tmp_manifest_path = BUILD_DIR / f".{MANIFEST_NAME}.tmp"
    tmp_manifest_path.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    os.replace(tmp_manifest_path, MANIFEST_PATH)

    artifact_bytes = _total_dir_bytes(BUILD_DIR)
    if artifact_bytes >= MAX_ARTIFACT_BYTES:
        raise RuntimeError(
            f"Build artifacts size {artifact_bytes} bytes >= limit {MAX_ARTIFACT_BYTES} bytes"
        )

    print(f"[build] OK in {elapsed:.3f}s (avail_ram={avail_gib:.2f} GiB)")
    print(f"[build] compiler: {compiler_line}")
    print(f"[build] dll:      {DLL_PATH} ({dll_size} bytes)")
    print(f"[build] src_sha:  {src_combined}")
    print(f"[build] dll_sha:  {dll_sha256}")
    print(
        f"[build] sizes:    sources={src_bytes} B (<1MiB), artifacts={artifact_bytes} B (<12MiB)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
