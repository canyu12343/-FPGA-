"""Verilator -> actual 1494-byte Ethernet frames -> production OSC9 parser.

No sockets. Only data from a named, locally regenerated synthetic fixture
is accepted. The camera model and disparity never come from case labels.
"""
from metric_wire_build_v10 import (example,folder,verify_program,BASE,ROOT,HERE,
    source,Path,fixed,signature,cp,need,load,sys,re,verify)
import numpy as np
import metric_wire_fixture_v10 as fixture
import strip_overlay_v10 as strip_hw
import workcell_overlay_v10 as cell_hw
from physical_profile_v10 import cv2
from geometry_v10 import metric_input_v10 as mi,metric_scene_v10 as mg,region_oracle
import udp_contest_v9 as wire
from datetime import datetime
import os,time,struct,subprocess,json,zlib
OUT=ROOT/"board_test_kit/results_v10"
PREAMBLE=b"\x55"*7+b"\xd5"
def optical(meta):
    if meta["source_profile"]:
        grid,prop=source(meta["source_profile"])
        v=json.loads(Path(prop['source']).read_text(encoding='utf-8-sig'))
    else:grid,prop,v=example()
    if meta.get("cell"):prop=cell_hw.rebind(prop)
    elif meta.get("strip"):prop=strip_hw.rebind(prop)
    need(meta.get("epoch",90)==prop["epoch"] and meta["grid"]==signature(grid) and meta['code']==prop['wire_id'] and prop['params']==meta['params'],
         "fixture calibration differs from installed ROM")
    return grid,prop,v
def start(d,exe,raw,seq,phase):
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    a=subprocess.run([exe,str(phase),str(seq)],input=raw.tobytes(),capture_output=True,cwd=d,env=env,timeout=1400)
    log=a.stderr.decode('ascii','replace').strip()
    print(log,flush=True)
    need(a.returncode==0,"cycle-level contract")
    fields=log.split()
    need(fields[0]=="EVENTS" and len(fields)==12,"certification data")
    trace=dict(zip(("opened","fired","seen","commit","packets","bytes","used","peak","led","hash","regions"),map(int,fields[1:])))
    need(trace["opened"]==1 and trace["fired"]==trace["seen"]==640*480
            and trace["packets"]==1600 and trace["bytes"]==len(a.stdout)==1494*1600,"transaction length")
    return a.stdout,trace
def parse(data,dec):
    need(len(data)==1494*1600,"Ethernet count")
    last=None
    for i in range(1600):
        b=data[1494*i:1494*(i+1)]
        need(b[:8]==PREAMBLE and zlib.crc32(b[8:-4])==int.from_bytes(b[-4:],"little"),"preamble/FCS")
        need(b[20:22]==b"\x08\x00" and b[22]==0x45 and b[31]==17 and
             struct.unpack_from(">H",b,24)[0]==1468 and tuple(b[34:38])==(192,168,77,2) and
             struct.unpack_from(">HHH",b,42)==(52010,52010,1448),"IPv4/UDP")
        s=sum(struct.unpack_from(">10H",b,22))
        need(((s&65535)+(s>>16))==65535,"IP checksum")
        body=b[50:-4]
        need(wire.HEAD.unpack_from(body)[2]==i,"packet sequence")
        last=dec.push(body,wire.SOURCE,100.+i/48000.)
        need((last is not None)==(i==1599),"terminal block "+str(dict(dec.counts)))
    need(dec.validated==1 and dec.counts['complete']==1,"grid verification")
    return last

def inspect(packet,trace,raw,grid,profile,seq):
    geom=mg.FrameGeometry(profile)
    decoder=mi.MetricDecoder(geom.wire,grid,signature(grid))
    f=parse(packet,decoder)
    need(f["frame_id"]==seq and np.array_equal(f["raw_left"],raw[:,:,0]) and
         np.array_equal(f["raw_right"],raw[:,:,1]),"stereo order/incorrect raw stream")
    codes=f["disp_q"]
    if geom.strip:
        active,support=mg.desk_strip_v10.foreground(codes,f["conf"])
        codes=np.where(active,codes,np.uint16(0))
    if geom.cell:codes,stats=mg.workcell_v10.admitted(codes)
    oracle=region_oracle.topology(codes)
    if geom.cell:oracle.update(stats)
    if geom.strip:oracle["support_rows"]=support
    c=f['certificate']
    need(oracle["crc"]==trace["hash"] and oracle["components"]==trace["regions"],"CCL hash")
    audit=geom.check(f)
    need(c["commit_ticks"]==trace["commit"] and (1,2,4,6)[c["global_alert"]]==trace["led"],"lamp or timestamp")
    pt=geom.sample(f,320,240)
    before=time.perf_counter()
    value=geom.inspect(f)
    elapsed_ms=1000*(time.perf_counter()-before)
    print("hardware",oracle,c["global_alert"],c["alert_ms"],"ms","host",value["reason"],round(elapsed_ms,1),flush=True)
    return dict(oracle=oracle,certificate=c,check=audit,pixel=pt,solve=value,host_fit_ms=elapsed_ms,
                valid_rate=round(1.-c['invalid']/(640*480),5),trusted_rate=round(1.-c['excluded']/(640*480),5))
def main(k,labels):
    need(len(labels)==len(set(labels)) and labels and all(t in fixture.CASES for t in labels),"named tests required")
    d,exe,meta=verify_program(k)
    grid,prop,v=optical(meta)
    mi.build()
    src={p.name:fixed(p) for p in (Path(__file__),Path(fixture.__file__),Path(mg.__file__),
          Path(mi.__file__),Path(wire.__file__),Path(mg.box.__file__),Path(region_oracle.__file__),Path(mg.box.table.__file__))}
    if meta.get("cell"):
        for p in (Path(mg.workcell_v10.__file__),Path(cell_hw.__file__)):src[p.name]=fixed(p)
    if meta.get("strip") or meta.get("cell"):
        for p in (Path(mg.desk_strip_v10.__file__),Path(strip_hw.__file__)):src[p.name]=fixed(p)
    run="opticwire_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    folder=OUT/run
    folder.mkdir(exist_ok=False)
    print(run,flush=True)
    cp.save(folder/"input.json",dict(engine=k,exe=fixed(exe),sources=src,labels=labels,
           test_only=True,synthetic=True,image_files=False,epoch=prop["epoch"],locator=prop.get("locator","all"),grid=signature(grid),solver=mi.version()))
    for i,name in enumerate(labels):
        seq=401+list(fixture.CASES).index(name)
        print("TEST",name,datetime.now().isoformat(),flush=True)
        raw=fixture.canvas(v,name)
        wirebytes,trace=start(d,exe,raw,seq,(i*11)%27)
        # No dimensions are passed beyond this point until scoring.
        decoded=inspect(wirebytes,trace,raw,grid,prop,seq)
        item=dict(trace=trace,source_digest=signature(raw.tobytes()),wire_digest=signature(wirebytes),**decoded)
        cp.save(folder/(name+".json"),item)
        verdict=fixture.score(name,decoded["solve"])
        cp.save(folder/(name+"_score.json"),verdict)
        print(name,verdict,flush=True)
    print("DONE",len(labels),"transport and identity tests, see individual geometry results",flush=True)
if __name__=="__main__":main(sys.argv[1],sys.argv[2:])
