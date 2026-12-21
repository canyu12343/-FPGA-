"""Read-only comparison on all pixels, both luma channels, Q6, flags and CCL."""
from optic_bench_v10 import ROOT,verified,folder,OUT,need,subprocess,os,json,fixed,np,cp,unpack,signature,N,sys,Path
from cadence_budget import model
from calib_and_lut import remap_bilinear_fixed
from datetime import datetime

def raw():
    def pattern(offset):
        x=np.arange(N,dtype=np.uint32)+offset
        k=x*np.uint32(8126131)
        k^=k>>16
        return ((k*np.uint32(15351365))>>24).astype("u1").reshape(480,640)
    return [pattern(i) for i in (0,34)]
def raster(d,meta):
    rom=bytes.fromhex((d/"src/grid_boot.hex").read_text(encoding="ascii"))
    grid=unpack(rom)
    need(signature(grid)==meta["grid"],"map bytes")
    g=np.frombuffer(grid,"<i2").reshape(31,41,4)
    expected=[]
    for j,eye in enumerate(raw()):
        a,b=cp.lut_grid_to_pixel_coords_q4(g[:,:,2*j:2*j+2],640,480)
        expected.append(remap_bilinear_fixed(eye,a,b))
    return np.stack(expected,axis=-1)

def parse(d,mode,n,spacing):
    name=f"{mode}_{spacing}_{n}"
    f=d/(name+".txt")
    lines=f.read_bytes().splitlines()
    need(len(lines)==1602*n+1 and lines[-1]==b"DRAINED","incomplete trace")
    result=[]
    for i in range(n):
        data=lines[1602*i:1602*i+1602]
        ticks=[]
        for j,part in enumerate(data[:1600]):
            mark,idx,which,cycle=part.split()
            need(mark==b"B" and int(idx)==i and int(which)==j,"block order")
            ticks.append(int(cycle))
        head=data[-2].split()
        tail=data[-1].split()
        need(head[0]==b"F" and int(head[1])==i and tail[0]==b"P","event order")
        end,stalls,fg,flags,crc=map(int,head[2:])
        peak,regions,largest,chk,hits=map(int,tail[1:])
        need((crc&0xffffffff)==chk and end>ticks[-1] and min(np.diff(ticks))>=192,"event or CRC")
        result.append(dict(launch=ticks[:-1]+[end],last_pixel=ticks[-1],done=end,
            sample=f"{name}_{i}.bin",stalls=stalls,raw_peak=peak,cc=[fg,flags,regions,largest,chk,hits]))
    return f,result
def compare(k,n,spacing):
    d=folder(k)
    meta,exe=verified(d)
    expected=raster(d,meta)
    traces={}
    samples=[]
    report=dict(run=k,calibration="analytic",input="deterministic integer-shift pair",
        physical=False,width=640,height=480,period=spacing,frames=n,
        engine=fixed(exe),manifest=fixed(d/"manifest.json"),controller=fixed(Path(__file__)),
        budget=meta["budget"],timing={},samples=samples)
    for mode in ("fixed","rows"):
        src,rd=parse(d,mode,n,spacing)
        traces[mode]=rd
        summary={key:[r[key] for r in rd] for key in ("done","last_pixel","raw_peak","stalls")}
        summary["trace"]=fixed(src)
        summary["mac_estimate"]=model(rd,spacing,2464,6)
        summary["release_first"]=[r["launch"][0] for r in rd]
        summary["late_vs_899517"]=[r["done"]-899517 for r in rd]
        report["timing"][mode]=summary
        print(mode,summary)
    for i in range(n):
        fields=[]
        cc=[]
        for mode in ("fixed","rows"):
            r=traces[mode][i]
            g=np.fromfile(d/r["sample"],dtype=np.uint8)
            need(g.size==5*N,"raster length")
            fields.append(g.reshape(480,640,5))
            cc.append(r["cc"])
        delta=np.count_nonzero(fields[0]!=fields[1],axis=(0,1))
        bad=[np.count_nonzero(k[:,:,3:]!=expected,axis=(0,1)).tolist() for k in fields]
        disp=fields[1][:,:,0].astype(np.uint16)+256*fields[1][:,:,1].astype(np.uint16)
        item=dict(frame=i,delta=delta.tolist(),remap=bad,locator=cc,valid=int(((disp>0)&(disp<6144)).sum()),
                   codes=[signature(z.tobytes()) for z in fields])
        samples.append(item)
        print('frame',i,item["delta"],bad,cc[0]==cc[1],cc[0],item["valid"])
    report["equal"]=all(a["codes"][0]==a["codes"][1] and a["locator"][0]==a["locator"][1]
                         and not np.any(a['remap']) and a['valid']>5000 for a in samples)
    report["all_valid"]=all(a["locator"][1][1]==0 for a in samples)
    report["safe_raw"]=all(r["raw_peak"]<meta["budget"]["raw_capacity"] and r["stalls"]==0 for r in traces["rows"])
    report["pass_core"]=report["equal"] and report["safe_raw"] and report["all_valid"]
    path=OUT/("optic_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    cp.save(path,report)
    print(path.name,report["pass_core"])
    need(report["pass_core"],"core comparison failed")
if __name__=="__main__":compare(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
