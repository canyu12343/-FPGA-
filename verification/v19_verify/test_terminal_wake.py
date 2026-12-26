"""Build one offline queue probe. --loopback additionally uses two local UDP ports only."""
import argparse
from datetime import datetime
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess


HERE = Path(__file__).resolve()
ROOT = HERE.parents[2]
QUEUE = ROOT / "software/host_pc/geometry_v11/udp_queue.cpp"
TEST = HERE.with_suffix(".cpp")
OUTPUT = ROOT / ".sim_out/v19/terminal_wake"
TOOLCHAIN = Path("D:/computer/mingw64/bin/g++.exe")
FLAGS = ("-std=c++17", "-O2", "-static", "-Wall", "-Wextra", "-Werror",
         "-Wl,--no-insert-timestamp")


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def run(loopback, compiler):
    if os.name != "nt" or OUTPUT.resolve() != OUTPUT:
        raise ValueError("Win64 and local build folder required")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    source = {p.relative_to(ROOT).as_posix(): digest(p) for p in (QUEUE, TEST, HERE)}
    trial = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    executable = OUTPUT / ("test_"+trial+".exe")
    if executable.exists() or executable.is_symlink():
        raise ValueError("occupied build path")
    env = dict(os.environ, TEMP=str(OUTPUT), TMP=str(OUTPUT), TMPDIR=str(OUTPUT))
    options = dict(check=True, cwd=OUTPUT, env=env, creationflags=subprocess.CREATE_NO_WINDOW)
    subprocess.run([str(compiler), *FLAGS, str(TEST), "-lws2_32", "-o", str(executable)],
                   timeout=40, **options)
    if executable.resolve() != executable:
        raise ValueError("redirected executable")
    argv = [str(executable)] + (["--loopback"] if loopback else [])
    result = subprocess.run(argv, timeout=25, text=True, stdout=subprocess.PIPE, **options)
    print(result.stdout.strip())
    if any(digest(ROOT / p) != h for p, h in source.items()):
        raise ValueError("changed code")
    witness = dict(binary=digest(executable), source=source, loopback=loopback, hardware=False,
                   messages=result.stdout.splitlines(), flags=FLAGS, compiler=digest(compiler))
    data = json.dumps(witness, sort_keys=True, indent=2).encode("ascii")
    with executable.with_suffix(".json").open("xb") as handle:
        handle.write(data)
    seal = sha256(data).hexdigest()
    with executable.with_suffix(".sha256").open("x", encoding="ascii") as handle:
        handle.write(seal+"\n")
    print(executable.with_suffix(".json").name, seal, "queue", source[QUEUE.relative_to(ROOT).as_posix()])


if __name__ == "__main__":
    from track_limits import restrict
    restrict()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--loopback", action="store_true")
    parser.add_argument("--compiler", default=TOOLCHAIN, type=Path)
    run(**vars(parser.parse_args()))
