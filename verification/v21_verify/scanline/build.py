#!/usr/bin/env python3
"""Standalone single-process DLL builder for V21 scanline stereo engine.

Usage (from repository root D:\\FPGA):
    python -B -X utf8 verification/v21_verify/scanline/build.py
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

# Support running as a script without requiring package installation.
_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from verification.v21_verify.scanline._paths import (  # noqa: E402
    BUILD_DIR,
    DLL_NAME,
    DLL_PATH,
    EXPECTED_ABI_VERSION,
    MANIFEST_PATH,
    MAX_ARTIFACT_BYTES,
    MAX_SOURCE_BYTES,
    REPO_ROOT,
    SCANLINE_DIR,
    compute_sources_digests,
    enforce_min_ram,
    set_low_priority,
    sha256_file,
)

COMPILER_FLAGS = [
    "-std=c++17",
    "-O3",
    "-mavx2",
    "-mpopcnt",
    "-fno-exceptions",
    "-fno-rtti",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-shared",
    "-static-libgcc",
    "-static-libstdc++",
]

LINKER_FLAGS = [
    "-Wl,-Bstatic",
    "-lwinpthread",
    "-Wl,-Bdynamic",
]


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
        print("Error: build.py accepts no command-line arguments (fixed build output path).", file=sys.stderr)
        return 2

    set_low_priority()
    avail_gib = enforce_min_ram()

    src_bytes = _total_dir_bytes(SCANLINE_DIR)
    if src_bytes >= MAX_SOURCE_BYTES:
        raise RuntimeError(f"Source directory size {src_bytes} bytes >= limit {MAX_SOURCE_BYTES} bytes")

    gxx = shutil.which("g++")
    if not gxx:
        raise RuntimeError("Local MinGW g++ not found in PATH")

    if BUILD_DIR.resolve() != BUILD_DIR:
        raise RuntimeError("Refusing redirected scanline build directory")
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    if any(p.is_symlink() or p.resolve() != p for p in (DLL_PATH, MANIFEST_PATH)):
        raise RuntimeError("Refusing redirected scanline build output")
    # Redirect compiler temporary files strictly inside BUILD_DIR.
    env = os.environ.copy()
    env["TMP"] = str(BUILD_DIR)
    env["TEMP"] = str(BUILD_DIR)

    ver_proc = _run_no_shell([gxx, "--version"], env)
    if ver_proc.returncode != 0:
        raise RuntimeError(f"g++ --version failed: {ver_proc.stderr.strip()}")
    compiler_line = (ver_proc.stdout.splitlines() or ["unknown"])[0].strip()

    src_per_file, src_combined = compute_sources_digests()
    cpp_path = SCANLINE_DIR / "scanline_v6.cpp"

    cmd = [gxx, *COMPILER_FLAGS, str(cpp_path), "-o", str(DLL_PATH), *LINKER_FLAGS]
    t0 = time.perf_counter()
    proc = _run_no_shell(cmd, env)
    elapsed = time.perf_counter() - t0

    if proc.returncode != 0:
        print("[build] g++ compilation failed:", file=sys.stderr)
        if proc.stdout:
            print(proc.stdout, file=sys.stderr)
        if proc.stderr:
            print(proc.stderr, file=sys.stderr)
        return proc.returncode

    if not DLL_PATH.is_file():
        raise RuntimeError(f"Expected DLL was not created: {DLL_PATH}")

    dll_sha256 = sha256_file(DLL_PATH)
    dll_size = DLL_PATH.stat().st_size

    manifest = {
        "abi_version": EXPECTED_ABI_VERSION,
        "dll_name": DLL_NAME,
        "dll_sha256": dll_sha256,
        "dll_size": dll_size,
        "sources": src_per_file,
        "sources_digest": src_combined,
        "compiler_path": gxx,
        "compiler_version": compiler_line,
        "flags": [*COMPILER_FLAGS, *LINKER_FLAGS],
    }
    MANIFEST_PATH.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    artifact_bytes = _total_dir_bytes(BUILD_DIR)
    if artifact_bytes >= MAX_ARTIFACT_BYTES:
        raise RuntimeError(f"Build artifacts size {artifact_bytes} bytes >= limit {MAX_ARTIFACT_BYTES} bytes")

    print(f"[build] OK in {elapsed:.3f}s (avail_ram={avail_gib:.2f} GiB)")
    print(f"[build] compiler: {compiler_line}")
    print(f"[build] dll:      {DLL_PATH} ({dll_size} bytes)")
    print(f"[build] src_sha:  {src_combined}")
    print(f"[build] dll_sha:  {dll_sha256}")
    print(f"[build] sizes:    sources={src_bytes} B (<1MiB), artifacts={artifact_bytes} B (<12MiB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
