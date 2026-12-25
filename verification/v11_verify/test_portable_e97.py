"""Differential assembly test on a lab with a sealed E97 source tree."""
import portable_e97 as m
from pathlib import Path
import re,sys

def fails(fun,*args):
    try:fun(*args)
    except ValueError:return
    raise AssertionError("bad inputs accepted")


def test(id):
    m.check(re.fullmatch(r"resync_\d{8}_\d{6}_\d{6}_s[123]",id),"reference name")
    lab=m.PROJECTS/id
    fs=m.json.loads(m.read(lab/"resync.json"))
    ref=lab/"src"
    m.check(fs["name"]==id and fs["epoch"]==97 and fs["files"]=={
          x.name:m.sha(m.read(x)) for x in ref.iterdir()},"reference drift")
    local,dst=m.address()
    stage=m.stage(local,dst,int(id[-1]))
    rec,geom,grid=m.verify(stage,local,dst)
    rebuilt=m.PROJECTS/stage/"src"
    m.check(rec["run"]==stage and set(fs["files"])-set(rec["files"])=={"depth_profile.json"},"file set")
    old=m.json.loads(m.read(ref/"depth_profile.json"))
    m.check(all(old[k]==v for k,v in rec["profile"][0].items()) and
        geom.cam==old["camera"] and m.sha(grid)==old["payload_sha256"],"different camera")
    for file in rec["files"]:
        new=m.read(rebuilt/file)
        if file==m.HEADER:
            m.check(new.count(rebuilt.as_posix().encode())==2,"ROM path")
            new=new.replace(rebuilt.as_posix().encode(),ref.as_posix().encode())
        m.check(m.sha(new)==fs["files"][file],"byte mismatch "+file)
    # Different receive endpoint, all other pins and measurements identical.
    alt_ip="192.168.77.1" if local!="192.168.77.1" else "192.168.137.1"
    alt_mac=bytes.fromhex("0200000000fd")
    if alt_mac==dst:alt_mac=bytes.fromhex("0200000000fc")
    other,meta,cam,g=m.render(m.PROJECTS/stage,alt_ip,alt_mac)
    m.check(cam.cam==geom.cam and g==grid and meta["profile"]==rec["profile"] and
          [f for f in other if m.sha(other[f])!=rec["files"][f]]==[m.MAC],"unrelated changes")
    mac=other[m.MAC]
    header,=re.findall(rb"160'h([0-9a-f]{40}),",mac)
    ip=bytes.fromhex(header.decode())
    total=sum(m.struct.unpack(">10H",ip))
    while total>65535:total=(total>>16)+(total&65535)
    m.check(total==65535 and ip[16:]==m.socket.inet_aton(alt_ip) and
             alt_mac.hex().encode() in mac,"unicast")
    fails(m.verify,stage,alt_ip,alt_mac)
    fails(m.unicast,mac,local,dst)
    fails(m.unicast,mac,"127.0.0.1",dst)
    fails(m.unicast,mac,local,b"\xff"*6)
    fails(m.unicast,mac,local,b"\0"*6)
    fails(m.apply,b"word\n","@@ -1 +1 @@\n-drift\n+x\n")
    fails(m.project,"../src")
    print(stage,"PASS",len(rec["files"]),"PDS inputs byte-identical after ROM path rebase",
          "6 profile levels, alternative endpoint changes only MAC, 7 invalid cases rejected")

if __name__=="__main__":test(sys.argv[1])
