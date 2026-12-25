"""Archive the old stimulus, a simulated boundary monitor and explicit control-plane models."""
import argparse,hashlib,io,json,os,re,subprocess,sys,tempfile,zipfile
from pathlib import Path
from export_dot_bundle import snapshot,require,sha,ROOT,SAVE,SIM

D=Path(__file__).resolve().parent
SIMULATED="depth_20261220_130023_940"

def assemble():
    original=snapshot(SIMULATED)
    require(hashlib.sha256(original["SHA256.json"]).hexdigest()=="cee1343464b1246b47c1ef5cce434f69e7149bdd0e6efc4d27c3ee7a4482e9a6","baseline")
    probe=(D/"tb_io_contract_v9.svh").read_bytes()
    drivers=(D/"tb_io_drivers_v9.svh").read_bytes()
    files={"cloud_io_pair.py":(D/"cloud_io_pair.py").read_bytes()}
    hashes={}
    for name in ("trace","ports"):
        group=dict(original)
        group.pop("SHA256.json")
        bench=group["tb_depth_stream_v9.sv"]
        require(bench.count(b"    assign octet=dut.octet;")==1,"fixture")
        bench=bench.replace(b"    assign octet=dut.octet;",probe+b"\n    assign octet=dut.octet;")
        require(b"force dut." in bench,"reference monitor")
        if name=="ports":
            bench,n=re.subn(rb"    always_comb begin\s+force dut\.init_done=lock_ok;.*?force dut\.link=link_ok;\s+end",b"",bench,flags=re.S)
            require(n==1 and not b"force dut." in bench,"ambiguous drivers")
            for module in ("ov5640_dual_init_sync","phy_v8","vts_servo_v7"):
                key="src/"+module+".v"
                require(key in group,"not an original module")
                match,=re.findall(rb"module "+module.encode()+rb"\b.+?endmodule",drivers,re.S)
                group[key]=b"// SIMULATION MODEL ONLY\n"+match+b"\n"
        group["tb_depth_stream_v9.sv"]=bench
        group["SHA256.json"]=json.dumps({k:hashlib.sha256(v).hexdigest() for k,v in group.items()},indent=2,sort_keys=True).encode()
        hashes[name]=hashlib.sha256(group["SHA256.json"]).hexdigest()
        files.update({name+"/"+k:v for k,v in group.items()})
    data=io.BytesIO()
    with zipfile.ZipFile(data,"w") as z:
        for k,v in sorted(files.items()):
            require(not re.search(rb'(?i)[A-Z]:[\\/]|01_code|blind_eval|teammate_field_kit|datasets_external|@gmail\.com|PRIVATE KEY|canyu12343',v),"private")
            z.writestr(zipfile.ZipInfo(k,(2026,1,1,0,0,0)),v,compress_type=zipfile.ZIP_DEFLATED)
    return data.getvalue(),hashes

def export():
    raw,hashes=assemble()
    key=hashlib.sha256(raw).hexdigest()
    path=SAVE/("PG200_IO_"+key[:12]+".zip")
    with tempfile.TemporaryDirectory(dir=SIM) as run:
        with zipfile.ZipFile(io.BytesIO(raw)) as z:
            require(z.testzip() is None,"zip failure")
            z.extractall(run)
        subprocess.run([sys.executable,"-B","-s","cloud_io_pair.py","--check"],cwd=run,check=True)
        from dot_worker import table
        for name in hashes:
            sub=Path(run)/name
            (sub/"depth_profile.vh").write_text(table(True)[0],encoding="ascii")
            env=dict(os.environ,VERILATOR_ROOT="D:/cerc01/oss-cad-suite/share/verilator")
            cmd=["D:/cerc01/oss-cad-suite/bin/verilator_bin.exe","--lint-only","--top-module","tb_depth_stream_v9","-I.",
                 *["-Wno-"+k for k in "WIDTH CASEINCOMPLETE UNSIGNED CMPCONST UNUSED DECLFILENAME BLKSEQ PINMISSING MULTIDRIVEN LATCH".split()],
                 "tb_depth_stream_v9.sv",*map(str,sorted((sub/"src").glob("*.v")))]
            subprocess.run(cmd,cwd=sub,env=env,check=True)
    if path.exists():require(path.read_bytes()==raw,"immutable")
    else:
        with path.open("xb") as out:out.write(raw)
    print(path,len(raw),key)

if __name__=="__main__":export()

