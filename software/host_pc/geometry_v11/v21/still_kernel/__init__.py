"""OmniStereo V21 stereo still-frame optical stability kernel.

Exposes explicit ``build()`` and ``compare(a, b) -> (left_score, right_score)``.
Zero import side effects; ``compare()`` never triggers implicit compilation and
raises ``StillKernelError`` when the verified artifact is missing or invalid.
"""
from __future__ import annotations

import ctypes
import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

__all__ = ["build", "compare", "StillKernelError", "FRAME_DTYPE", "SUPPORTED_SHAPES"]

EXPECTED_ABI_VERSION = 1
EXPECTED_POINTER_BITS = 64
REQUIRED_IEEE_FLAGS = 0x7  # STRICT_IEEE | NO_FMA | NO_FASTMATH
PIXEL_STRIDE = 7

FRAME_DTYPE = np.dtype(
    [
        ("raw_left", "u1"),
        ("raw_right", "u1"),
        ("left", "u1"),
        ("right", "u1"),
        ("disp_q", "<u2"),
        ("conf", "u1"),
    ]
)
SUPPORTED_SHAPES = ((480, 640), (720, 1280))

DLL_NAME = "still_kernel_v21.dll"
MANIFEST_NAME = "still_kernel_v21.manifest.json"
EXPECTED_DLL_RELPATH = ".sim_out/v21/still_kernel/still_kernel_v21.dll"
SOURCE_FILES = ("still_kernel.h", "still_kernel.cpp")

MAX_SOURCE_BYTES = 1 * 1024 * 1024
MAX_DLL_BYTES = 4 * 1024 * 1024
MAX_ARTIFACT_BYTES = 8 * 1024 * 1024
MAX_MANIFEST_BYTES = 64 * 1024

KERNEL_DIR = Path(__file__).resolve().parent
REPO_ROOT = KERNEL_DIR.parents[4]
BUILD_DIR = REPO_ROOT / ".sim_out" / "v21" / "still_kernel"
DLL_PATH = BUILD_DIR / DLL_NAME
MANIFEST_PATH = BUILD_DIR / MANIFEST_NAME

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

_LOAD_LIBRARY_SEARCH_SYSTEM32 = 0x00001000
_LOCK = threading.Lock()
_CACHED_FN = None
_CACHED_KEY: tuple[str, str] | None = None
_LOADED_HANDLES: dict[tuple[str, str], ctypes.WinDLL] = {}


class StillKernelError(RuntimeError):
    """Raised when the native still_kernel DLL is missing, tampered, or incompatible."""


def _is_reparse(path: Path) -> bool:
    if path.is_symlink():
        return True
    if sys.platform == "win32":
        try:
            st = os.lstat(path)
            if getattr(st, "st_file_attributes", 0) & 0x0400:
                return True
        except OSError:
            return False
    return False


def _verify_no_redirection(path: Path, expected_parent: Path | None = None) -> None:
    if _is_reparse(path):
        raise StillKernelError(f"Refusing symlink/reparse path: {path}")
    resolved = path.resolve()
    if resolved != path:
        raise StillKernelError(f"Refusing redirected path: {path} -> {resolved}")
    if expected_parent is not None and resolved.parent != expected_parent:
        raise StillKernelError(f"Unexpected parent for {path}: {resolved.parent}")


def _sha256_file(path: Path, max_bytes: int) -> tuple[str, int, bytes]:
    if not path.is_file():
        raise StillKernelError(f"Required file missing: {path}")
    if os.lstat(path).st_size > max_bytes:
        raise StillKernelError(f"File exceeds size limit ({max_bytes} B): {path}")
    data = path.read_bytes()
    if len(data) > max_bytes:
        raise StillKernelError(f"File exceeds size limit ({max_bytes} B): {path}")
    return hashlib.sha256(data).hexdigest(), len(data), data


def _sources_digests(kernel_dir: Path = KERNEL_DIR) -> tuple[dict[str, str], str]:
    per_file: dict[str, str] = {}
    comb = hashlib.sha256()
    for name in SOURCE_FILES:
        src = kernel_dir / name
        if _is_reparse(src):
            raise StillKernelError(f"Refusing symlinked source: {src}")
        digest, _, _ = _sha256_file(src, MAX_SOURCE_BYTES)
        per_file[name] = digest
        comb.update(name.encode("utf-8") + b"\0" + digest.encode("ascii") + b"\n")
    return per_file, comb.hexdigest()


def _verify_pe64_dll(data: bytes, path: Path) -> None:
    if len(data) < 0x100 or data[:2] != b"MZ":
        raise StillKernelError(f"Invalid DOS/PE header: {path}")
    pe_off = struct.unpack_from("<I", data, 0x3C)[0]
    if pe_off + 26 > len(data) or data[pe_off : pe_off + 4] != b"PE\x00\x00":
        raise StillKernelError(f"Invalid PE signature: {path}")
    machine, _, _, _, _, opt_size, chars = struct.unpack_from("<HHIIIHH", data, pe_off + 4)
    if machine != 0x8664 or (chars & 0x2000) == 0:
        raise StillKernelError(f"Not an AMD64 DLL (machine=0x{machine:04x}, chars=0x{chars:04x}): {path}")
    if opt_size < 2 or pe_off + 24 + opt_size > len(data):
        raise StillKernelError(f"Invalid PE optional header size: {path}")
    opt_magic = struct.unpack_from("<H", data, pe_off + 24)[0]
    if opt_magic != 0x020B:
        raise StillKernelError(f"Expected PE32+ (0x020B), got 0x{opt_magic:04x}: {path}")


def _check_host() -> None:
    if sys.platform != "win32" or struct.calcsize("P") * 8 != EXPECTED_POINTER_BITS or sys.byteorder != "little":
        raise StillKernelError("still_kernel requires 64-bit little-endian Windows")


def _free_library(dll: ctypes.WinDLL) -> None:
    handle = getattr(dll, "_handle", None)
    if handle:
        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.FreeLibrary.argtypes = [ctypes.c_void_p]
        k32.FreeLibrary.restype = ctypes.c_int
        k32.FreeLibrary(ctypes.c_void_p(handle))


def _verify_and_load(
    build_dir: Path = BUILD_DIR,
    kernel_dir: Path = KERNEL_DIR,
    expected_relpath: str = EXPECTED_DLL_RELPATH,
):
    _check_host()
    if not build_dir.is_dir():
        raise StillKernelError(f"Missing build directory: {build_dir} (call still_kernel.build() first)")
    _verify_no_redirection(build_dir)

    manifest_path = build_dir / MANIFEST_NAME
    dll_path = build_dir / DLL_NAME
    if not manifest_path.is_file() or not dll_path.is_file():
        raise StillKernelError(f"Missing still_kernel artifact in {build_dir} (call still_kernel.build() first)")
    _verify_no_redirection(manifest_path, expected_parent=build_dir)
    _verify_no_redirection(dll_path, expected_parent=build_dir)

    _, _, m_raw = _sha256_file(manifest_path, MAX_MANIFEST_BYTES)
    try:
        manifest = json.loads(m_raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise StillKernelError(f"Corrupted manifest JSON: {exc}") from exc
    if not isinstance(manifest, dict):
        raise StillKernelError("Manifest must be a JSON object")

    if type(manifest.get("abi_version")) is not int or manifest["abi_version"] != EXPECTED_ABI_VERSION:
        raise StillKernelError(f"ABI version mismatch: {manifest.get('abi_version')!r}")
    if type(manifest.get("pointer_bits")) is not int or manifest["pointer_bits"] != EXPECTED_POINTER_BITS:
        raise StillKernelError(f"Pointer width mismatch: {manifest.get('pointer_bits')!r}")
    if manifest.get("dll_name") != DLL_NAME or manifest.get("dll_relpath") != expected_relpath:
        raise StillKernelError("Manifest DLL name or path mismatch")

    exp_sha = manifest.get("dll_sha256")
    exp_size = manifest.get("dll_size")
    if (
        not isinstance(exp_sha, str)
        or len(exp_sha) != 64
        or any(c not in "0123456789abcdef" for c in exp_sha)
        or type(exp_size) is not int
        or not (0 < exp_size <= MAX_DLL_BYTES)
    ):
        raise StillKernelError("Invalid manifest dll_sha256 or dll_size")

    src_map, src_digest = _sources_digests(kernel_dir)
    if manifest.get("sources") != src_map or manifest.get("sources_digest") != src_digest:
        raise StillKernelError("still_kernel DLL out of date with C++ sources; rebuild required")

    act_sha, act_size, dll_bytes = _sha256_file(dll_path, MAX_DLL_BYTES)
    if act_size != exp_size:
        raise StillKernelError(f"DLL size mismatch: disk={act_size}, manifest={exp_size}")
    _verify_pe64_dll(dll_bytes, dll_path)
    if act_sha != exp_sha:
        raise StillKernelError(f"DLL SHA-256 mismatch: disk={act_sha}, manifest={exp_sha}")
    _verify_no_redirection(dll_path, expected_parent=build_dir)

    key = (str(dll_path), act_sha)
    with _LOCK:
        dll = _LOADED_HANDLES.get(key)
        if dll is None:
            try:
                dll = ctypes.WinDLL(str(dll_path), winmode=_LOAD_LIBRARY_SEARCH_SYSTEM32)
            except OSError as exc:
                raise StillKernelError(f"Failed to load DLL {dll_path}: {exc}") from exc
            try:
                f_abi = dll.still_kernel_abi_version
                f_bits = dll.still_kernel_pointer_bits
                f_flags = dll.still_kernel_ieee_flags
                f_cmp = dll.still_kernel_compare_u8x7
                f_abi.argtypes = []; f_abi.restype = ctypes.c_uint32
                f_bits.argtypes = []; f_bits.restype = ctypes.c_uint32
                f_flags.argtypes = []; f_flags.restype = ctypes.c_uint32
                f_cmp.argtypes = [
                    ctypes.c_void_p,
                    ctypes.c_void_p,
                    ctypes.c_size_t,
                    ctypes.c_size_t,
                    ctypes.c_size_t,
                    ctypes.c_void_p,
                ]
                f_cmp.restype = ctypes.c_int32
                if int(f_abi()) != EXPECTED_ABI_VERSION:
                    raise StillKernelError("Loaded DLL ABI version mismatch")
                if int(f_bits()) != EXPECTED_POINTER_BITS:
                    raise StillKernelError("Loaded DLL pointer width mismatch")
                if (int(f_flags()) & REQUIRED_IEEE_FLAGS) != REQUIRED_IEEE_FLAGS:
                    raise StillKernelError("Loaded DLL missing strict IEEE-754 flags")
            except Exception as exc:
                _free_library(dll)
                if isinstance(exc, StillKernelError):
                    raise
                raise StillKernelError(f"DLL ABI binding failed: {exc}") from exc
            _LOADED_HANDLES[key] = dll
    return dll.still_kernel_compare_u8x7, key


def _reset_cache() -> None:
    global _CACHED_FN, _CACHED_KEY
    with _LOCK:
        _CACHED_FN = None
        _CACHED_KEY = None


def _get_compare_fn():
    global _CACHED_FN, _CACHED_KEY
    fn = _CACHED_FN
    if fn is not None:
        return fn
    fn, key = _verify_and_load(BUILD_DIR, KERNEL_DIR, EXPECTED_DLL_RELPATH)
    with _LOCK:
        _CACHED_FN = fn
        _CACHED_KEY = key
    return fn


def _validate_frame(frame: object, name: str) -> tuple[int, int]:
    if type(frame) is not np.ndarray:
        raise TypeError(f"{name} must be an exact numpy.ndarray")
    if frame.ndim != 2 or frame.shape not in SUPPORTED_SHAPES:
        raise ValueError(f"{name} shape must be (480, 640) or (720, 1280), got {frame.shape}")
    if (
        frame.dtype != FRAME_DTYPE
        or frame.dtype.itemsize != PIXEL_STRIDE
        or frame.dtype.fields["raw_left"][1] != 0
        or frame.dtype.fields["raw_right"][1] != 1
    ):
        raise TypeError(f"{name} dtype must match native 7-byte DTYPE")
    if frame.flags.writeable:
        raise ValueError(f"{name} must be read-only (flags.writeable == False)")
    h, w = frame.shape
    if not frame.flags.c_contiguous or frame.strides != (w * PIXEL_STRIDE, PIXEL_STRIDE):
        raise ValueError(f"{name} must be C-contiguous with native (W*7, 7) strides (no broadcast)")
    return h, w


def compare(a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    """Compare optical stability of two read-only native exposures (raw_left, raw_right).

    Returns ``(float(left_score), float(right_score))`` equivalent to
    ``burst.change(a[field].copy(), b[field].copy())``. Does not verify depth,
    camera identity, or release authorization, and never builds implicitly.
    """
    ha, wa = _validate_frame(a, "a")
    hb, wb = _validate_frame(b, "b")
    if ha != hb or wa != wb:
        raise ValueError(f"Frame shape mismatch: a={a.shape}, b={b.shape}")

    fn = _get_compare_fn()
    out = (ctypes.c_double * 2)()
    rc = int(
        fn(
            a.__array_interface__["data"][0],
            b.__array_interface__["data"][0],
            ha,
            wa,
            ha * wa * PIXEL_STRIDE,
            ctypes.byref(out),
        )
    )
    if rc != 0:
        raise StillKernelError(f"still_kernel_compare_u8x7 failed with code {rc}")
    return float(out[0]), float(out[1])


def build() -> dict[str, object]:
    """Explicit single-process compilation to fixed .sim_out/v21/still_kernel/."""
    _check_host()
    gxx = shutil.which("g++")
    if not gxx:
        raise StillKernelError("Local MinGW g++ not found in PATH")

    if BUILD_DIR.exists() and (_is_reparse(BUILD_DIR) or BUILD_DIR.resolve() != BUILD_DIR):
        raise StillKernelError(f"Refusing redirected build directory: {BUILD_DIR}")
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    _verify_no_redirection(BUILD_DIR)
    for p in (DLL_PATH, MANIFEST_PATH):
        if p.exists():
            _verify_no_redirection(p, expected_parent=BUILD_DIR)

    src_map, src_digest = _sources_digests(KERNEL_DIR)
    env = os.environ.copy()
    env["TMP"] = str(BUILD_DIR)
    env["TEMP"] = str(BUILD_DIR)
    flags = getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0)

    ver = subprocess.run(
        [gxx, "--version"], cwd=str(REPO_ROOT), env=env, shell=False,
        capture_output=True, text=True, encoding="utf-8", errors="replace",
        creationflags=flags, check=False,
    )
    if ver.returncode != 0:
        raise StillKernelError(f"g++ --version failed: {ver.stderr.strip()}")
    compiler_line = (ver.stdout.splitlines() or ["unknown"])[0].strip()

    tmp_dll = BUILD_DIR / f".{DLL_NAME}.tmp"
    t0 = time.perf_counter()
    proc = subprocess.run(
        [gxx, *COMPILER_FLAGS, str(KERNEL_DIR / "still_kernel.cpp"), "-o", str(tmp_dll)],
        cwd=str(REPO_ROOT), env=env, shell=False,
        capture_output=True, text=True, encoding="utf-8", errors="replace",
        creationflags=flags, check=False,
    )
    elapsed = time.perf_counter() - t0
    if proc.returncode != 0:
        if tmp_dll.exists():
            tmp_dll.unlink()
        raise StillKernelError(f"g++ compilation failed:\n{proc.stderr or proc.stdout}")

    dll_sha, dll_size, dll_bytes = _sha256_file(tmp_dll, MAX_DLL_BYTES)
    _verify_pe64_dll(dll_bytes, tmp_dll)
    os.replace(tmp_dll, DLL_PATH)

    manifest = {
        "abi_version": EXPECTED_ABI_VERSION,
        "pointer_bits": EXPECTED_POINTER_BITS,
        "dll_name": DLL_NAME,
        "dll_relpath": EXPECTED_DLL_RELPATH,
        "dll_sha256": dll_sha,
        "dll_size": dll_size,
        "sources": src_map,
        "sources_digest": src_digest,
        "compiler_path": gxx,
        "compiler_version": compiler_line,
        "flags": list(COMPILER_FLAGS),
    }
    tmp_man = BUILD_DIR / f".{MANIFEST_NAME}.tmp"
    tmp_man.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    os.replace(tmp_man, MANIFEST_PATH)

    total_bytes = sum(f.stat().st_size for f in BUILD_DIR.rglob("*") if f.is_file())
    if total_bytes >= MAX_ARTIFACT_BYTES:
        raise StillKernelError(f"Artifact directory exceeds {MAX_ARTIFACT_BYTES} bytes: {total_bytes}")

    _reset_cache()
    _verify_and_load(BUILD_DIR, KERNEL_DIR, EXPECTED_DLL_RELPATH)
    return {
        "dll_path": str(DLL_PATH),
        "dll_size": dll_size,
        "dll_sha256": dll_sha,
        "sources_digest": src_digest,
        "compiler": compiler_line,
        "elapsed_s": elapsed,
    }
