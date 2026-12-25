"""Clause 22 SDR pin test, old false-positive, actual polling interval and fault injection."""
from pathlib import Path
from datetime import datetime
import hashlib,os,subprocess,json,sys,re,argparse

ROOT=Path(__file__).resolve().parents[2]
DIR=ROOT/".sim_out/v9"
RTL=ROOT/"hardware/pds_board_vga64/gbe_v9/phy_v8.v"
OLD=ROOT/"hardware/pds_board_vga64/io_v8/phy_v8.v"
TB=Path(__file__).with_name("tb_phy_negotiated_v9.sv")
HERE=Path(__file__).resolve()
BASE=ROOT/"verification/board_test_kit/results_v9"
BIN=Path("D:/cerc01/oss-cad-suite/bin")
TESTS={"legacy":(OLD,"-DLEGACY","REPRO legacy reports 100M as enabled with partner 1G ability, PHYSR polls=0"),
       "real":(RTL,"-DPRODUCTION","PASS production fail-close cycles="),
       "faults":(RTL,"","PASS phy_negotiated addr=21 PHYSR=")}


def need(ok,name):
    if not ok:raise ValueError(name)


def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()


def signature():return {f.relative_to(ROOT).as_posix():sha(f) for f in (RTL,OLD,TB,HERE)}


def receipt(d):
    need(d.resolve().parent==DIR and re.fullmatch(r"phy_test_\d{8}_\d{6}_\d{6}",d.name),"directory")
    meta=json.loads((d/"inputs.json").read_bytes())
    need(meta==signature(),"stale PHY test")
    logs={}
    for label,(_,_,marker) in TESTS.items():
        f=d/(label+".log")
        t=f.read_text()
        need(t.startswith(marker) and "FATAL" not in t and "ERROR" not in t and "$finish" in t,label)
        logs[label]={"log":sha(f),"vvp":sha(d/(label+".vvp")),"first":t.splitlines()[0]}
    polls,=re.findall(r"PHYSR=(\d+)",logs["faults"]["first"])
    off,=re.findall(r"cycles=(\d+)",logs["real"]["first"])
    need(int(polls)>=25 and 135000<int(off)<170000,"polling")
    return dict(project=d.name,src=meta,logs=logs,simulated_only=True,field_verified=False)


def checked(p):
    need(p.resolve().parent==BASE and p.suffix==".json","receipt path")
    r=json.loads(p.read_bytes())
    need(p.stem==r["project"] and receipt(DIR/p.stem)==r,"stale pin test")
    return r


def run():
    d=DIR/("phy_test_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    d.mkdir()
    print(d,flush=True)
    env=dict(os.environ,PATH=os.pathsep.join((str(BIN),str(BIN.parent/"lib"),os.environ["PATH"])))
    (d/"inputs.json").write_text(json.dumps(signature(),indent=2))
    for label,(rtl,opt,_) in TESTS.items():
        args=[BIN/"iverilog.exe","-g2012","-s",TB.stem,"-o",label+".vvp"]
        subprocess.run(args+([opt] if opt else [])+[rtl,TB],cwd=d,env=env,timeout=60,check=True)
        with (d/(label+".log")).open("xb") as f:
            subprocess.run([BIN/"vvp.exe",label+".vvp"],cwd=d,env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
        print((d/(label+".log")).read_text().splitlines()[0],flush=True)
    p=BASE/(d.name+".json")
    with p.open("x") as f:json.dump(receipt(d),f,indent=2)
    return p


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check",type=Path)
    opt=cli.parse_args()
    target=opt.check or run()
    checked(target)
    print("PASS",target,sha(target))

