"""Full-frame cell reference. Raw vectors are entirely synthetic."""
from test_scene import BIN,TemporaryDirectory,os,subprocess
from dev_pixels import WORK,ROOT,RESULTS,Path,sha,store,stamp,require,np
from display_predict import METHODS,select,BLANK
from udp_contest_v9 import DTYPE

SRC=ROOT/"hardware/pds_board_vga64/contest_v11/view_cell_v11.v"
TB=Path(__file__).with_name("tb_view_cell.sv")


def generate(seed):
    rng=np.random.default_rng(700+seed)
    v=np.zeros((480,640),DTYPE)
    v["left"]=rng.integers(0,256,v.shape,dtype=np.uint8)
    if seed==0:
        # All 16-bit Q6 values, same codes inside the cells.
        v["disp_q"]=np.arange(76800,dtype=np.int32).reshape(240,320).repeat(2,0).repeat(2,1)
        v["conf"]=194
    elif seed==1:
        # Permute around adjacent order gaps and the phase boundaries.
        v["conf"]=rng.choice([66,194,194,194,194,194,2,18,0,130],v.shape)
        x=rng.choice([1,5,63,64,100,765,1024,1951,3072,5103,6143],(240,320))
        v["disp_q"]=x.repeat(2,0).repeat(2,1)+rng.choice([0,0,-63,-64,-65,63,64,65],v.shape)
    else:
        v["disp_q"]=rng.integers(1,6144,v.shape,dtype=np.uint16)
        v["conf"]=rng.integers(0,256,v.shape,dtype=np.uint8)
        v["conf"][230:]=66
        v["disp_q"][230:]=1200+rng.integers(-40,41,(250,640))
    a=dict(zip(METHODS,select(v),strict=True))["majority"].astype(int)
    light=v["left"].reshape(240,2,320,2).sum(axis=(1,3),dtype=np.int32)
    rank=np.where(a<1024,a//64,np.where(a<3072,12+a//256,18+a//512))
    out=np.where(a==BLANK,0,(rank+1)*16)+(light*15+512)//1024
    word=(v["left"].astype("u4")<<24)|(v["conf"].astype("u4")<<16)|v["disp_q"]
    require(out.max()<=511 and (out>=0).all(),"video data")
    return word,out


def run():
    env=dict(os.environ,PATH=os.pathsep.join((str(BIN),str(BIN.parent/"lib"),os.environ["PATH"])))
    def call(cmd,where):
        result=subprocess.run(list(map(str,cmd)),env=env,cwd=where,capture_output=True,timeout=180)
        text=result.stdout.decode("utf-8","replace")+result.stderr.decode("utf-8","replace")
        require(result.returncode==0,str(result.returncode)+" "+text[-1500:])
        return text
    outputs=[]
    with TemporaryDirectory(dir=WORK) as root:
        d=Path(root)
        for k in range(3):
            a,b=generate(k)
            for s,x in (("raw",a),("ref",b)):
                file=d/(s+str(k)+".hex")
                np.savetxt(file,x.reshape(-1),fmt="%x")
                outputs.append(sha(file))
        call([BIN/"iverilog.exe","-g2012","-s","tb_view_cell","-o","unit",SRC,TB],d)
        report=call([BIN/"vvp.exe","unit"],d)
        require(report.startswith("PASS 3x307200 pixels 230400 cells 70892 stalls"),report)
    name="cell_"+stamp()+".json"
    print(report.strip(),name,store(RESULTS/name,dict(outputs=outputs,report=report,physical=False,
           proofs={p.name:sha(p) for p in (Path(__file__),TB,SRC,TB.with_name("display_predict.py"))})))


if __name__=="__main__":run()
