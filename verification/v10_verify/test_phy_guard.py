"""New real-rate and injected-fault pin tests for the non-EEE PG200 image."""
from lab_wire import ROOT,OSS,HERE,need,datetime,sha,read,sys,write,encode,subprocess,os,json,Path,re
PHY=ROOT/"hardware/pds_board_vga64/contest_v10/phy_v10.v"
TB=HERE/"tb_phy_guard_v10.sv"
HOME=ROOT/".sim_out/v10"

def signature():
    return {p.name:sha(p) for p in (PHY,TB,Path(__file__))}

def proof(name):
    need(re.fullmatch(r"phy_guard_\d{8}_\d{6}_\d{6}",name),"bad name")
    d=HOME/name
    need(signature()==json.loads(read(d/"src.json")),"stale PHY proof")
    logs={p:read(d/(p+'.log')) for p in ('real','faults')}
    need(all(s.startswith('PASS ') and '$finish' in s and 'FATAL' not in s and 'ERROR' not in s for s in logs.values()),'PHY test failed')
    delay=int(re.search(r"cycles=(\d+)",logs['real'])[1])
    need(135000<delay<=190000 and int(re.search(r'PHYSR=(\d+)',logs['faults'])[1])>=25,"wrong poll period")
    return dict(name=name,sources=signature(),delay=delay,logs={p:sha(d/(p+'.log')) for p in logs})

def run():
    d=HOME/("phy_guard_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    d.mkdir()
    print(d.name,flush=True)
    write(d/"src.json",encode(json.dumps(signature())))
    env=dict(os.environ,PATH=os.pathsep.join((str(OSS),str(OSS.parent/"lib"),os.environ["PATH"])))
    for label,flags in (("real",["-DPRODUCTION"]),("faults",[])):
        subprocess.run([OSS/"iverilog.exe","-g2012",*flags,"-s",TB.stem,"-o",label+".vvp",PHY,TB],
                       cwd=d,env=env,timeout=50,check=True)
        with (d/(label+".log")).open("xb") as out:
            rc=subprocess.run([OSS/"vvp.exe",label+".vvp"],stdout=out,stderr=subprocess.STDOUT,cwd=d,env=env,timeout=120)
        print(read(d/(label+".log")),flush=True)
        rc.check_returncode()
    print(proof(d.name))
if __name__=="__main__":run()
