"""Offline integrity check for a fresh clone. Only reads the published checkout."""
import hashlib
import json
from pathlib import Path, PurePosixPath
import sys

ROOT = Path(__file__).resolve().parents[1]
RIG = "verification/teammate_field_kit/same_rig/"
BOARD = "hardware/pds_board_vga64/"
PRODUCT = BOARD + "contest_v11/same_camera/"


def require(test, message):
    if not test:
        raise ValueError(message)


def source(name):
    path = PurePosixPath(name)
    require(not path.is_absolute() and ".." not in path.parts and "\\" not in name
            and ":" not in name and path.parts[0] in {"hardware", "software", "verification"},
            f"Unexpected path {name}")
    item = ROOT / path
    require(item.resolve() == item and item.is_file(), f"Missing or redirected file {name}")
    return item


def verify(name, expected):
    blob = source(name).read_bytes().replace(b"\r\n", b"\n")
    require(hashlib.sha256(blob).hexdigest() == expected, f"Digest mismatch {name}")


def check():
    for folder in ("io_v8", "io_v9", "sync_v9", "depth_v9", "gbe_v9", "contest_v9", "contest_live_v9"):
        name = BOARD + folder + "/sources.txt"
        names = source(name).read_text(encoding="utf-8-sig").splitlines()
        leaves = set()
        for path in names:
            require(path.startswith("hardware/"), f"Not a hardware source in {name}")
            leaves.add(source(path).name.casefold())
        require(names and len(leaves) == len(names), f"Empty or duplicate entries in {name}")
    print("PASS 7 board source lists")

    # E97 is an archived build recipe. Its relative names belong to that recipe.
    manifest = json.loads(source(PRODUCT + "assembly.json").read_bytes())
    require(manifest["epoch"] == 97 and len(manifest["files"]) == 58, "E97 source count")
    for row in manifest["files"]:
        verify("hardware/" + row["src"], row["sha"])
    verify(PRODUCT + "apply.diff", manifest["patch"])
    sensor = "verification/" + manifest["sensor"]
    verify(sensor, manifest["calib"])
    print("PASS 58 E97 inputs, patch and camera calibration")

    binding = json.loads(source(RIG + "binding.json").read_bytes())
    require(len(binding["files"]) == 14 and binding["files"][sensor] == manifest["calib"],
            "Field kit does not match E97")
    for name, digest in binding["files"].items():
        verify(name, digest)
    print("PASS 14 field-kit inputs")

    entries = ("prepare_station.py", "workstation.py", "contest_studio.py",
               "parcel_view_entry.py", "restore_station.ps1")
    for name in entries:
        source("verification/v11_verify/" + name)
    print("PASS station entry points. No camera, programmer, network or captured frames used.")


if __name__ == "__main__":
    try:
        check()
    except (ValueError, OSError, KeyError, IndexError, TypeError) as err:
        sys.exit(f"FAIL {err}")
