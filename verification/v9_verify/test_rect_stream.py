"""Original 4-bank interpolator, candidate Q8 pixel path and cycle-aligned oracle.

Controls, signed monitor and valid-pixel oracle have distinct checks. No camera
images or evaluation sets are touched. Evidence is persisted per invocation.
"""
from grid_precision import (optics,inputs,need,sha,read,ROOT,OUT,Path,np,cv2,datetime,
                            make_grid,expand,limits,rel,json,argparse)
from rect_grid_v9 import image,Q8_SAME
import subprocess,os,re
HERE=Path(__file__).resolve()
SIM=ROOT/".sim_out/v9"
SOURCES=[ROOT/"hardware/fpga_core/grid_lut_interp.v",ROOT/"hardware/fpga_core/remap_residual_v9.v",HERE.with_name("tb_rect_grid_v9.sv")]
BIN=Path("D:/cerc01/oss-cad-suite/bin")
IVER=BIN/"iverilog.exe"
VVP=BIN/"vvp.exe"
CASES=["guard","identity","signed","b3_l","b3_r","vga"]
MASK=65535


def fingerprint():
    return {**inputs(),**{rel(p):sha(p) for p in [*SOURCES,HERE]},
            **{p.name:sha(p) for p in (IVER,VVP)}}


def hex_values(a,bits):
    return (("\n".join(("%0*x"%(bits,t)) for t in a.ravel()))+"\n").encode("ascii")


def patterns(tag):
    if tag in ("identity","signed"):
        w,h=80,64
        y,x=np.indices((h,w),"f")
        grid=make_grid(x,y,Q8_SAME)
        if tag=="signed":
            # Random, non-affine displacements under 3 px. Exercises negative
            # floor, alternation of the four banks and packed address rounding.
            grid=np.random.default_rng(824).integers(-768,769,size=grid.shape,dtype="<i2")
    else:
        (w,h),eyes=optics("VGA" if tag=="vga" else "B3")
        K,D,R,P=eyes[int(tag=="b3_r")]
        x,y=cv2.initUndistortRectifyMap(K,D,R,P,(w,h),cv2.CV_32FC1)
        grid=make_grid(x,y,Q8_SAME)
    source=np.random.default_rng(94061).integers(0,256,size=(h,w),dtype="u1")
    source[:4,:16]=255
    a,b=expand(grid,(w,h),Q8_SAME)
    valid,info=limits(a,b,8)
    out,expected=image(source,grid,Q8_SAME)
    need(np.array_equal(valid,expected),"different legal addresses")
    y,x=np.ogrid[:h,:w]
    dx=(a-x*256).astype("i8")
    dy=(b-y*256).astype("i8")
    need(max(dx.max(),dy.max())<=32767 and min(dx.min(),dy.min())>=-32768,"residual overflow")
    nodes=grid.astype("i8")
    nodes=(nodes[:,:,0]&MASK)|((nodes[:,:,1]&MASK)<<16)
    word=(dx&MASK)|((dy&MASK)<<16)|(out.astype("i8")<<32)|(valid.astype("i8")<<40)
    offsets=dict(W=w,H=h,LAG=info["lookahead"]+3,ROWS=64 if w==640 else 32,
                 BUBBLES=int(tag!="vga" and tag!="identity"))
    need(offsets["LAG"]+info["lookback"]+2<offsets["ROWS"],"unsafe ring size")
    blob={"grid.hex":hex_values(nodes,8),"image.hex":hex_values(source,2),"gold.hex":hex_values(word,11)}
    return offsets,blob,int(valid.sum()),int(nodes.size)


def launch(d,top,params):
    env=dict(os.environ,PATH=os.pathsep.join([str(BIN),str(BIN.parent/"lib"),os.environ["PATH"]]))
    flags=[f"-P{top}.{k}={v}" for k,v in params.items()]
    for name,command in (("compile",[IVER,"-g2012","-s",top,*flags,"-o","test.vvp",*SOURCES]),
                         ("simulate",[VVP,"test.vvp"])):
        with (d/(name+".log")).open("xb") as fd:
            subprocess.run(list(map(str,command)),cwd=d,stdout=fd,stderr=subprocess.STDOUT,env=env,check=True,timeout=1800)


def unit(d,tag,run):
    if run:d.mkdir()
    if tag=="guard":
        top="tb_q8_protect_v9";opt={};data={}
        first="PASS Q8 guard checks=28 poison=3 collision=6 miss=8"
    else:
        top="tb_rect_grid_v9"
        opt,data,n,nodes=patterns(tag)
        w,h=opt["W"],opt["H"]
        bubbles=(sum(i%71==1 or i%131==0 or i%53==9 for i in range(w*(h+opt["LAG"]))) if opt["BUBBLES"] else 0)
        first=(f"PASS Q8 size={w}x{h} nodes={nodes} tokens={w*h} trusted={n} bubbles={bubbles} "+
               f"lag={opt['LAG']} rows={opt['ROWS']}")
    for key,val in data.items():
        p=d/key
        if run:
            with p.open("xb") as f:f.write(val)
        need(p.read_bytes()==val,"different vectors")
    if run:launch(d,top,opt)
    log=(d/"simulate.log").read_text()
    need(log.splitlines()[0]==first and log.count("$finish called")==1 and
         not any(t in log for t in ("FATAL","WARNING","ERROR")) and (d/"compile.log").stat().st_size==0,
         "incomplete or incorrect simulation")
    print(tag,first,flush=True)
    return dict(result=first,params=opt,artifacts={f.name:sha(f) for f in sorted(d.iterdir()) if f.is_file()})


def all_tests(folder,tags,run):
    need(folder.parent==SIM and re.fullmatch(r"rect_q8_\d{8}_\d{6}_\d{6}",folder.name) and
         tags in [CASES,CASES[:-1]],"unknown coverage")
    before=fingerprint()
    parts={tag:unit(folder/tag,tag,run) for tag in tags}
    need(before==fingerprint(),"changed logic")
    return dict(folder=folder.name,scope="simulation only",rtl="residual_q8_16",sources=before,
                tested_on_board=False,matched_disparity=False,integrated=False,cases=parts)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--quick",action="store_true")
    p.add_argument("--check",type=Path)
    o=p.parse_args()
    cv2.setNumThreads(1)
    if o.check:
        path=o.check
        existing=read(path)
        need(existing==all_tests(SIM/path.stem,list(existing["cases"]),False),"fixture changes")
    else:
        folder=SIM/("rect_q8_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        print(folder,flush=True)
        folder.mkdir()
        result=all_tests(folder,CASES[:-1] if o.quick else CASES,True)
        path=OUT/(folder.name+".json")
        with path.open("x") as f:json.dump(result,f,indent=2)
    print("PASS",path,sha(path))

