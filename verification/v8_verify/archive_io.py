"""Publish one eligible, self-contained bench snapshot. No programmer interaction."""
from pathlib import Path
import zipfile
import report as r

b = r.board(r.IOID)
if not b['eligible']:
    raise SystemExit("Board gate failed")
io = r.SIM/r.IOID
pnr = io/'prj_tasks/pnr_1'
files = [Path(b["image"]), pnr/'report_timing/io_v8.rtr', pnr/'place_route/io_v8.ror',
         io/'status.txt',io/'hashes.csv',io/'build.log',*list((io/'src').glob('*')),
         *list((r.SIM/r.TESTID).glob('*.log')),r.SIM/r.TESTID/'source_hashes.csv',
         *list(r.CHAIN.glob('*.log')),r.CHAIN/'hashes.csv',r.SIM/'test_host_full.log',
         r.SIM/'loopback.log',r.RES/'board.json',r.ROOT/'docs/OMNISTEREO_V8_BRINGUP.md']
files.extend(r.ROOT/f for f in r.read(r.IO/"sources.txt").splitlines())
files.extend([r.IO/name for name in ("build.ps1","build.tcl","io_v8.fdc","sources.txt")])
files.extend([r.ROOT/"hardware/fpga_core/sgm_feedback_v6.v",pnr/"place_route/ports_defalut_attribute.txt"])
for package in ("verification/v8_verify","software/host_pc","verification/sim_python"):
    files.extend(f for f in (r.ROOT/package).iterdir() if f.suffix in (".py",".sv",".ps1"))
if any(not f.is_file() for f in files):
    raise FileNotFoundError([f for f in files if not f.is_file()])
out=r.RES/'verified_io'
out.mkdir(exist_ok=True)
name=out/('bench_'+b["sha256"][:12]+'.zip')
if r.read(r.RES/'board.json') != r.json.dumps(b,indent=2):
    raise SystemExit("Refresh report.py before archiving")
with zipfile.ZipFile(name,'x',zipfile.ZIP_DEFLATED) as z:
    for f in files:
        z.write(f, f.relative_to(r.ROOT).as_posix())
with zipfile.ZipFile(name) as z:
    assert z.testzip() is None
    assert r.hashlib.sha256(z.read(Path(b['image']).relative_to(r.ROOT).as_posix())).hexdigest()==b['sha256']
print(name, r.digest(name))
