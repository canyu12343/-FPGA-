"""Measure pixel/block release times on the checked 27 MHz VGA data path.

Synthetic stimuli only. No access to live streams. Delay a few line launches
to test the line pairer's ability to catch up without a new processing pause.
"""
from component_sim_build import (source,read,write,edit,encode,need,digest,ROOT,HERE,
                         sha,json,Path,sys,re)
from datetime import datetime
import os,subprocess,collections,time,math
OUT=ROOT/"board_test_kit/results_v10"
def locate(name):
    need(re.fullmatch(r"cadence_\d{8}_\d{6}_\d{3}",name),"trace id")
    d=ROOT/".sim_out/v10"/name
    need(d.resolve()==d,"unexpected folder")
    return d
def images(parent):
    files,cfg=source(parent)
    key="sim_desk_core_v10.cpp"
    code=files[key].decode("utf-8-sig")
    code=edit(code,'need(spacing==1829 || spacing==0,"invalid cadence");',
              'need(spacing>=1800 && spacing<=1850,"invalid cadence");')
    code=edit(code,'need(std::fread(buffer->data(),1,2*N,stdin)==2*N,"short input");',"""
            // The same synthetic pattern in both eyes at a fixed integer shift.
            for(int i=0;i<N;i++){
                auto fun=[](unsigned x)->u8{unsigned k=x*8126131u;k^=k>>16;return (k*15351365u)>>24;};
                (*buffer)[i*2]=fun(i);
                (*buffer)[i*2+1]=fun(i+34);
            }""")
    code=edit(code,'bool due=sent<N && t>=spacing*(sent/W);',"""
                int line=sent/W;
                int gate=spacing*line;
                // Normal, +/- 1 tick jitter, two and four line stalls. Late
                // starts can only delay, never request a physically early line.
                if(f==1)gate+=(line%2);
                if(f>=2 && (line==168 || line==466))gate+=(f==2?2:4)*spacing;
                bool due=sent<N && t>=gate;""")
    code=edit(code,"                    seen++;", """                    seen++;
                    if(seen%192==0)std::printf("B %d %d %d\\n",f,seen/192-1,t);""")
    code=edit(code,'need(std::fwrite(h,sizeof(h),1,stdout)==1,"short header");',
              'std::printf("F %d %d %d %d %d %d\\n",f,t,stalls,fg,loc_flags,crc);')
    code=edit(code,'need(std::fwrite(out->data(),1,5*N,stdout)==5*N,"short output");','(void)h;')
    files[key]=encode(code)
    return files,dict(parent=parent,base=cfg,recipe=sha(HERE/"build_cadence_v10.ps1"),
                      files={k:digest(v) for k,v in files.items()})
def stage(parent,name):
    d=locate(name)
    files,meta=images(parent)
    (d/"src").mkdir(parents=True)
    for k,b in files.items():write(d/"src"/k,b)
    write(d/"manifest.json",encode(json.dumps(meta,sort_keys=True,indent=2)))
def verify(name):
    d=locate(name)
    data=json.loads((d/"manifest.json").read_bytes())
    files,meta=images(data["parent"])
    need(meta==data and len(list((d/"src").iterdir()))==len(files)
         and all(v==(d/"src"/k).read_bytes() for k,v in files.items()),"changed trace source")
    exe=d/"obj/check.exe"
    need(exe.resolve()==exe and sha(exe)==read(d/"signed.txt").strip().lower(),"executable")
    return d,exe,data
def run(name,spacing,count):
    d,exe,data=verify(name)
    need(count in (1,2,4) and spacing in (1800,1828,1829,1830,1850),"trace mode")
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    out=d/("ticks_%d_%d.eof.txt"%(spacing,count))
    with out.open("xb") as f:
        r=subprocess.run([exe,str(count),str(spacing)],stdin=subprocess.DEVNULL,stdout=f,cwd=d,env=env,timeout=1800,check=True)
    inspect(name,spacing,count)
def parse(d,spacing,count):
    f=d/("ticks_%d_%d.eof.txt"%(spacing,count))
    z=f.read_bytes().splitlines()
    need(z[-1]==b"DRAINED" and len(z)==count*1601+1,"incomplete")
    rows=[]
    for i in range(count):
        v=[]
        for j,a in enumerate(z[1601*i:1601*i+1600]):
            kind,num,k,t=a.split()
            need(kind==b"B" and int(num)==i and int(k)==j,"block order")
            v.append(int(t))
        tail=z[1601*i+1600].split()
        need(tail[0]==b"F" and int(tail[1])==i and int(tail[3])==0 and int(tail[5])==0 and
             (i==0 or tail[4:]==z[1600].split()[4:]),"non-determinism or CCL error")
        need(all(192<=b-a for a,b in zip(v,v[1:])) and v[-1]<int(tail[2]),"invalid cadence")
        last=v[-1]
        v[-1]=int(tail[2])
        rows.append(dict(launch=v,last_pixel=last,done=v[-1],gap=max(b-a for a,b in zip(v,v[1:]))))
    return f,rows
def inspect(name,spacing,count):
    d,exe,data=verify(name)
    f,rows=parse(d,spacing,count)
    print("PASS",f.name,sha(f),[(t["done"],t["last_pixel"],t["gap"]) for t in rows])
if __name__=="__main__":
    action=sys.argv[1]
    if action=="stage":stage(*sys.argv[2:])
    elif action=="verify":print("Verified",verify(sys.argv[2])[0].name)
    elif action in ("inspect","run"):
        (run if action=="run" else inspect)(sys.argv[2],int(sys.argv[3]),int(sys.argv[4]))
    else:raise ValueError("action")
