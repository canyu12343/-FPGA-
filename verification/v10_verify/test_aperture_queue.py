from pathlib import Path
from aperture_stage_v10 import ROOT,QUEUE,HERE,require,digest
from datetime import datetime
import subprocess,os,json
BIN=Path("D:/cerc01/oss-cad-suite/bin")
def run():
    n="queue_ad_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    d=ROOT/".sim_out/v10"/n
    d.mkdir()
    tb=HERE/"tb_aperture_queue_v10.v"
    env=dict(os.environ,PATH=os.pathsep.join((str(BIN),str(BIN.parent/"lib"),os.environ["PATH"])))
    outputs=[]
    for l in (105,1923,3843):
        for i in (1,2):
            f=f"s{l}_{i}.vvp"
            cmd=[BIN/"iverilog.exe","-g2012","-s","tb_aperture_queue_v10",
                f"-Ptb_aperture_queue_v10.L={l}",f"-Ptb_aperture_queue_v10.I={i}","-o",f,tb,QUEUE]
            subprocess.run(cmd,check=True,timeout=25,cwd=d,env=env)
            p=subprocess.run([BIN/"vvp.exe",f],capture_output=True,cwd=d,env=env,timeout=80)
            log=(p.stdout+p.stderr).decode("utf8","replace")
            print(log.splitlines()[0],flush=True)
            require(p.returncode==0 and log.startswith(f"OK interval={i} peak={l} "),"queue failure")
            outputs.append(log)
    records=dict(outputs=outputs,source={p.name:digest(p.read_bytes()) for p in (QUEUE,tb,Path(__file__))})
    out=ROOT/"board_test_kit/results_v10"/(n+".json")
    with out.open("x",encoding="utf8") as f:json.dump(records,f,sort_keys=True)
    print(n,digest(out.read_bytes()))
if __name__=="__main__":run()

