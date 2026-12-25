"""Build the sensor diagnostic VGA engine with an independent synthetic-only port.

The simulator is a separately signed, non-deployable test design. It has no live
UDP, serial, desk or file input. Test chart bytes travel over anonymous pipes.
"""
from desk_core_build import (ROOT, HERE, read, sha, need, write, encode, digest, sys, json,
                             re, Path, design as camera_design)

def edit(s,old,new):
    need(s.count(old)==1,"test port mismatch "+old[:25])
    return s.replace(old,new)

def chart_port(data):
    s=data.decode("utf8")
    s="// Generated for synthetic chart tests only.\n"+s[s.index("#include"):]
    s=edit(s,"int spacing=std::atoi(argv[1]);","int frames=std::atoi(argv[1]);\n        const int spacing=0;")
    s=edit(s,'need(spacing==0 || spacing==1829,"invalid cadence");',
            'need(frames>0 && frames<=16,"invalid length");\n        _setmode(_fileno(stdout),_O_BINARY);')
    s=edit(s,"7*N>>();","2*N>>();\n        auto out=std::make_unique<std::array<u8,3*N>>();")
    s=edit(s,"f<8;","f<frames;")
    s=edit(s,"1,7*N,stdin)==7*N","1,2*N,stdin)==2*N")
    s=edit(s,"[sent*7];","[sent*2];")
    s=edit(s,"[sent*7+1];","[sent*2+1];")
    a,b=s.index("auto const* p="),s.index("seen++;")
    s=s[:a]+"""(*out)[seen*3]=u8(d.q);
                    (*out)[seen*3+1]=u8(d.q>>8);
                    (*out)[seen*3+2]=d.confidence;
                    """+s[b:]
    a,b=s.index('std::printf("FRAME'),s.index("std::fflush(stdout)")
    s=s[:a]+"""std::uint32_t h[6]={0x56313051u,unsigned(f),unsigned(t),unsigned(stalls),
                                unsigned(fg),unsigned(loc_flags)};
            need(std::fwrite(h,sizeof(h),1,stdout)==1,"short header");
            need(std::fwrite(out->data(),1,3*N,stdout)==3*N,"short output");
            """+s[b:]
    s=edit(s,'std::puts("DRAINED");','std::fputs("DRAINED",stdout);')
    return encode(s)

def locate(n):
    need(re.fullmatch(r"chart_\d{8}_\d{6}_\d{3}",n),"chart id")
    d=ROOT/".sim_out/v10"/n
    need(d.resolve()==d,"redirect")
    return d

def design(parent):
    files,cfg=camera_design(parent)
    files["sim_desk_core_v10.cpp"]=chart_port(files["sim_desk_core_v10.cpp"])
    return files,dict(parent=parent,camera=cfg,controller=sha(Path(__file__)),
               build=sha(HERE/"build_chart_v10.ps1"),files={k:digest(v) for k,v in files.items()})

def stage(n,parent):
    d=locate(n)
    files,cfg=design(parent)
    (d/"src").mkdir(parents=True)
    for f,v in files.items():write(d/"src"/f,v)
    write(d/"manifest.json",encode(json.dumps(cfg,sort_keys=True,indent=2)))

def verify(n):
    d=locate(n)
    cfg=json.loads(read(d/"manifest.json"))
    files,b=design(cfg["parent"])
    need(cfg==b and set(f.name for f in (d/"src").iterdir())==set(files) and
         all((d/"src"/k).read_bytes()==v for k,v in files.items()),"chart changed")
    p=d/"obj/check.exe"
    need(p.resolve()==p and sha(p)==read(d/"signed.txt").strip().lower(),"harness changed")
    return d,p

if __name__=="__main__":
    if len(sys.argv)==3:stage(*sys.argv[1:])
    else:print("VERIFIED",verify(sys.argv[1])[0].name)
