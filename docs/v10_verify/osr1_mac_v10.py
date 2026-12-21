"""Verify each physical octet, then replay only that stream to the host receiver."""
from direct_board import ip,receiver,OSS,need,read,sha,write,encode,Path,sys,os,subprocess
from test_row_input import image,packets,deliver
from test_row_unpack_v10 import packed,tx
from test_local_receiver import wire
from geometry_v10 import vertical_fit
import zlib,struct,hashlib

TB=Path(__file__).resolve().with_name('tb_osr1_mac_v10.sv')
def prepare(spec):
    grid=vertical_fit.nodes(spec["coefficients"]).tobytes()
    key=hashlib.sha256(grid).hexdigest()
    cfg=wire.Profile(epoch=spec["epoch"])
    need(key==spec["grid"] and spec["epoch"]==89 and zlib.crc32(grid)==spec["crc"],"grid required")
    v=image(58174,spec["coefficients"])
    data=v.tobytes()
    osc=packets(data,cfg,0xabcdefc1,91245697)
    osr=packed(data,osc)
    meta=[q[4:10]+q[22:28] for q in osr]
    pixels=v.view('u1').reshape(-1,7)[:,::-1].copy()
    fixed={"src_pixels.hex":(pixels.tobytes().hex("\n",7)+"\n").encode(),
           "src_meta.hex":("".join(v.hex()+"\n" for v in meta)).encode(),
           "src_cert.hex":(osr[-1][32:96].hex()+"\n").encode()}
    return cfg,grid,key,fixed,data,osr
def run(d,local,spec,create=False):
    cfg,grid,key,inputs,raw,packets0=prepare(spec)
    recipient=receiver(local)
    prefix=bytes.fromhex("55555555555555d5")+recipient+bytes.fromhex("024f535600020800")+ip(local)+bytes.fromhex("cb2acb2a05a80000")
    if create:
        for name,b in inputs.items():write(d/name,b)
        env=dict(os.environ,PATH=os.pathsep.join((str(OSS),str(OSS.parent/"lib"),os.environ["PATH"])))
        cmd=[OSS/"iverilog.exe","-g2012","-s",TB.stem,"-o","tx.vvp","src/contest_mac_v9.v",TB]
        subprocess.run(cmd,cwd=d,env=env,timeout=60,check=True)
        with (d/"osr_tx.log").open("xb") as log:
            subprocess.run([OSS/"vvp.exe","tx.vvp"],cwd=d,env=env,timeout=240,check=True,stdout=log,stderr=subprocess.STDOUT)
    need(all((d/k).read_bytes()==v for k,v in inputs.items()),"altered stimulus")
    log=read(d/'osr_tx.log')
    need("PASS OSR1 complete frame 1200" in log and all(k not in log for k in ("FATAL","WARNING","ERROR")),"MAC execution")
    b=(d/"osr_tx.bin").read_bytes()
    need(len(b)==1494*1200,"size")
    actual=[]
    for i,expected in enumerate(packets0):
        packet=b[1494*i:1494*(i+1)]
        need(packet[:50]==prefix and zlib.crc32(packet[8:-4])==int.from_bytes(packet[-4:],"little"),"Ethernet/FCS")
        need(packet[50:-4]==expected,"payload sequence "+str(i))
        actual.append(packet[50:-4])
    if create:tx.build()
    host=tx.PackedInput(cfg,grid,key)
    deliver(host,actual)
    need(host.dec.validated==1 and host.dec.witnesses==76800 and host.fast_count==1198
         and host.ring[-1]["raw"]==raw,"decoder output differs from original pixels")
    return dict(synthetic=True,wire="OSR1",packets=1200,canonical_bytes=len(raw),symbols=len(b),
               witnesses=host.dec.witnesses,driver=tx.version(),fixture=sha(Path(__file__)),tb=sha(TB),
               files={name:sha(d/name) for name in [*inputs,"tx.vvp","osr_tx.log","osr_tx.bin"]},
               origin=sha(TB.with_name("test_row_unpack_v10.py")),oracle=sha(TB.with_name("test_row_input.py")))

