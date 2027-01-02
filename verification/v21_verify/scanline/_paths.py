"""Fixed paths, integrity hashing, and Windows resource/priority guards for V21 scanline."""
from __future__ import annotations

import ctypes
import hashlib
from pathlib import Path

# Fixed repository-relative locations; caller overrides are intentionally disallowed.
SCANLINE_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCANLINE_DIR.parents[2]
BUILD_DIR = REPO_ROOT / ".sim_out" / "v21" / "scanline_build"
DLL_NAME = "v21_scanline_v6.dll"
MANIFEST_NAME = "v21_scanline_v6.manifest.json"
DLL_PATH = BUILD_DIR / DLL_NAME
MANIFEST_PATH = BUILD_DIR / MANIFEST_NAME

SOURCE_FILES = ("scanline_v6.h", "scanline_v6.cpp")
EXPECTED_ABI_VERSION = 0x00010001
MAX_SOURCE_BYTES = 1 * 1024 * 1024      # 1 MiB
MAX_ARTIFACT_BYTES = 12 * 1024 * 1024   # 12 MiB
MIN_AVAIL_RAM_GIB = 1.7


class _MemoryStatusEx(ctypes.Structure):
    _fields_ = [
        ("dwLength", ctypes.c_ulong),
        ("dwMemoryLoad", ctypes.c_ulong),
        ("ullTotalPhys", ctypes.c_ulonglong),
        ("ullAvailPhys", ctypes.c_ulonglong),
        ("ullTotalPageFile", ctypes.c_ulonglong),
        ("ullAvailPageFile", ctypes.c_ulonglong),
        ("ullTotalVirtual", ctypes.c_ulonglong),
        ("ullAvailVirtual", ctypes.c_ulonglong),
        ("ullAvailExtendedVirtual", ctypes.c_ulonglong),
    ]


class _ProcessMemoryCounters(ctypes.Structure):
    _fields_ = [
        ("cb", ctypes.c_ulong),
        ("PageFaultCount", ctypes.c_ulong),
        ("PeakWorkingSetSize", ctypes.c_size_t),
        ("WorkingSetSize", ctypes.c_size_t),
        ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
        ("QuotaPagedPoolUsage", ctypes.c_size_t),
        ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
        ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
        ("PagefileUsage", ctypes.c_size_t),
        ("PeakPagefileUsage", ctypes.c_size_t),
    ]


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def compute_sources_digests() -> tuple[dict[str, str], str]:
    per_file: dict[str, str] = {}
    combined = hashlib.sha256()
    for name in SOURCE_FILES:
        p = SCANLINE_DIR / name
        if not p.is_file():
            raise FileNotFoundError(f"Missing C++ source file: {p}")
        digest = sha256_file(p)
        per_file[name] = digest
        combined.update(name.encode("utf-8"))
        combined.update(b"\0")
        combined.update(digest.encode("ascii"))
        combined.update(b"\n")
    return per_file, combined.hexdigest()


def available_physical_memory_bytes() -> int:
    stat = _MemoryStatusEx()
    stat.dwLength = ctypes.sizeof(_MemoryStatusEx)
    ok = ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(stat))
    if not ok:
        raise OSError("GlobalMemoryStatusEx failed")
    return int(stat.ullAvailPhys)


def enforce_min_ram(min_gib: float = MIN_AVAIL_RAM_GIB) -> float:
    avail_gib = available_physical_memory_bytes() / float(1024 ** 3)
    if avail_gib < min_gib:
        raise MemoryError(
            f"Available physical RAM {avail_gib:.2f} GiB < required {min_gib:.2f} GiB; refusing heavy operation."
        )
    return avail_gib


def _current_process_handle() -> ctypes.c_void_p:
    k32 = ctypes.windll.kernel32
    k32.GetCurrentProcess.argtypes = []
    k32.GetCurrentProcess.restype = ctypes.c_void_p
    return ctypes.c_void_p(k32.GetCurrentProcess())


def _get_process_memory_counters() -> _ProcessMemoryCounters | None:
    counters = _ProcessMemoryCounters()
    counters.cb = ctypes.sizeof(_ProcessMemoryCounters)
    k32 = ctypes.windll.kernel32
    fn = getattr(k32, "K32GetProcessMemoryInfo", None)
    if fn is None:
        fn = ctypes.windll.psapi.GetProcessMemoryInfo
    fn.argtypes = [ctypes.c_void_p, ctypes.POINTER(_ProcessMemoryCounters), ctypes.c_ulong]
    fn.restype = ctypes.c_int
    ok = fn(_current_process_handle(), ctypes.byref(counters), counters.cb)
    return counters if ok else None


def process_peak_rss_mib() -> float:
    counters = _get_process_memory_counters()
    if counters is None:
        return -1.0
    return float(counters.PeakWorkingSetSize) / float(1024 * 1024)


def process_current_rss_mib() -> float:
    counters = _get_process_memory_counters()
    if counters is None:
        return -1.0
    return float(counters.WorkingSetSize) / float(1024 * 1024)


def set_low_priority() -> bool:
    """Lower current process scheduling priority to BELOW_NORMAL_PRIORITY_CLASS."""
    k32 = ctypes.windll.kernel32
    k32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
    k32.SetPriorityClass.restype = ctypes.c_int
    below_normal = 0x00004000
    return bool(k32.SetPriorityClass(_current_process_handle(), below_normal))
