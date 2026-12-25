"""Exact stage and dynamic command image for the dual-locator top."""
from rtl_replay_check import (WH,COUNT,sha,check,checked_run,pixels,get,store,entries,
                              Path,OUT,require,np,sys,re,hashlib)
from rtl_pairs_v10 import approved,driver,REF
from train_io import ROOT,SIM
from timing_v10 import inputs,BASE
from qualified_core import config
from geometry_v10.tile_gate import configure
import struct,shutil
FORMAT=struct.Struct("<8I")
SOURCE=Path(__file__).resolve()

def adapted():
    code=driver((SIM/REF/"src/sim_720p_verilator_v7.cpp").read_text()).decode()
    def edit(a,b):
        nonlocal code
        require(code.count(a)==1,f"missing anchor: {a}")
        code=code.replace(a,b)
    edit("        dut->in_frame_id = f;",r'''        snprintf(path,sizeof(path),"%s/cfg_%03d.bin",argv[2],f);
        FILE *cmd=fopen(path,"rb");
        uint32_t word[8];
        if(!cmd || fread(word,1,sizeof(word),cmd)!=sizeof(word) || fgetc(cmd)!=EOF || fclose(cmd))return 8;
        dut->in_plane_en=1;
        dut->in_plane_a_q16=word[0]&0xffffff;
        dut->in_plane_b_q16=word[1]&0xffffff;
        dut->in_plane_c_q16=word[2];
        dut->in_plane_margin_q4=word[3];
        dut->in_hint_v10=(uint64_t(word[4])<<48)|(uint64_t(word[5])<<32)|(uint64_t(word[6])<<16)|word[7];
        dut->in_frame_id = f;''')
    edit("        int saw_loc = 0, saw_obs = 0;",r'''        int saw_loc = 0, saw_obs = 0, saw_hint = 0;
        unsigned tiles=0;
        uint64_t accepted_time=0, legacy_time=0;''')
    edit("            if(dut->out_ref_valid){",r'''            // Change all live inputs after the first accepted camera beat.
            // The delayed rectifier must use the accepted descriptor instead.
            if(idx==1){
                dut->in_hint_v10=0;dut->in_plane_en=0;dut->in_plane_margin_q4=0x7fff;
                dut->in_plane_a_q16=0x7fffff;dut->in_plane_b_q16=0x800000;dut->in_plane_c_q16=0;
            }
            tiles+=dut->out_hint_sample_v10;
            if(dut->out_hint_done_v10){
                saw_hint++;
                accepted_time=total_cycles-f_start;
                if(dut->out_hint_fid_v10!=f || dut->out_hint_epoch_v10!=1 || dut->out_hint_count_v10!=tiles)
                    return 12;
                printf("hint=%d flags=%u mask=%u tiles=%u time=%llu",f,dut->out_hint_errors_v10,dut->out_hint_valid_v10,tiles,accepted_time);
                for(int j=0;j<4;j++){
                    auto xy=[&](uint64_t x){return unsigned((x>>(12*j))&4095);};
                    unsigned pos=j*20, word=pos/32, bit=pos%32;
                    uint64_t area=dut->out_hint_area_v10[word];
                    if(word<2) area|=uint64_t(dut->out_hint_area_v10[word+1])<<32;
                    printf(" x%d=%u y%d=%u X%d=%u Y%d=%u n%d=%u",j,xy(dut->out_hint_x0_v10),j,xy(dut->out_hint_y0_v10),
                        j,xy(dut->out_hint_x1_v10),j,xy(dut->out_hint_y1_v10),j,unsigned((area>>bit)&0xfffff));
                }
                puts("");
            }
            else if(dut->out_hint_valid_v10)return 13;
            if(dut->loc_valid) legacy_time=total_cycles-f_start;
            if(dut->out_ref_valid){''')
    edit("        bool ok=idx==NPIX",r'''        printf("credit=%d hint_time=%llu legacy_time=%llu cycles=%llu\n",f,accepted_time,legacy_time,cyc);
        bool ok=saw_hint==1 && idx==NPIX''')
    return code.encode()

def signatures():
    return {p.name:sha(p) for p in (SOURCE,SOURCE.with_name("run_attached.ps1"),SOURCE.with_name("rtl_pairs_v10.py"),
            ROOT/"software/host_pc/geometry_v10/tile_gate.py",ROOT/"software/host_pc/geometry_v10/plane_commands.py",
            ROOT/"software/host_pc/observation_map_v9.py")}

def profile(stage):
    require(re.fullmatch(r"\d{8}_\d{6}_\d{3}",stage),"bad PDS id")
    folder=BASE/stage
    spec=get(folder/"strategy.json")
    require(spec.get("hints") and spec["grid"] and spec["design"]=="octet" and spec["curve"],"wrong experiment")
    include=inputs(folder)
    ref=config()["recipe"]["files"]
    changes={k for k,h in ref.items() if h!=include[k]}
    require(changes=={"fpga_sys/stereo_vision_top.v","pds_championship/championship_v6_wrap.v"},"base core differs")
    top=(folder/"src/fpga_sys/stereo_vision_top.v").read_text(encoding="utf8")
    require("hint_credit || out_hint_done_v10" in top and "tile_search_v10 #" in top,"no credit")
    for k in ("tile_votes_v10.v","tile_regions_v10.v","tile_search_v10.v","tile_attach_v10.vh"):
        p=ROOT/"hardware/fpga_core"/k
        require(p.read_text() in top and sha(folder/"src/fpga_core"/k)==sha(p),"stale extension "+k)
    return folder,include

def stage_job(d,stage,write=False):
    folder,include=profile(stage)
    base=approved()
    src=d/"src"
    rtl={}
    for k in base["rtl"]:
        path=src/k
        if write:
            path.parent.mkdir(exist_ok=True,parents=True)
            shutil.copyfile(folder/"src"/k,path)
        require(sha(path)==include[k],"simulation source")
        rtl[k]=include[k]
    path=src/"attached.cpp"
    if write:
        with path.open("xb") as f:f.write(adapted())
    require(path.read_bytes()==adapted(),"modified driver")
    return dict(stage=stage,rtl=rtl,params=base["params"],inputs=include,driver=sha(path),sources=signatures())

def commands(d,name,n,write=False):
    target=checked_run(name)
    require(n in (4,COUNT),"smoke or full")
    partial=n!=COUNT
    if not partial:check(target)
    index=get(target/"index.json")
    items=[]
    for record in entries(target,index,partial):
        j=record["seq"]
        if j>n:break
        src=index["rows"][j-1]
        camera=src["cam"] if "cam" in src else index["rows"][src.get("original",1)-1]["cam"]
        l,_,q,c,_=pixels((target/f"depth_{j:03d}.bin").read_bytes())
        try:
            a=configure(l,q,c,camera)
            status=1
        except (ValueError,np.linalg.LinAlgError) as e:
            a=dict(a=0,b=0,c=0,margin=0,minimum=0,floor=0,middle=0,width=0,reason=str(e))
            status=0
        u=[a["a"],a["b"],a["c"],a["margin"],status,a["minimum"],a["floor"],(a["middle"]<<8)|a["width"]]
        packet=FORMAT.pack(*[int(v)&0xffffffff for v in u])
        path=d/f"cfg_{j:03d}.bin"
        if write:
            with path.open("xb") as f:f.write(packet)
        require(path.read_bytes()==packet,"incorrect command")
        source=target/f"lr_{j:03d}.bin"
        dst=d/source.name
        if write:shutil.copyfile(source,dst)
        require(sha(dst)==src["sha"],"wrong pixel pair")
        items.append(dict(frame=j,packet=sha(path),cfg=a,left_right=src["sha"],output=record["sha"],ok=status))
    require(len(items)==n,"not enough observations")
    return dict(frames=n,partial=partial,source=name,inputs=sha(target/"index.json"),
                replay_reference=None if partial else sha(OUT/(name+".json")),items=items)

def destination(name):
    require(re.fullmatch(r"attached_\d{8}_\d{6}_\d{3}",name),"bad job")
    return SIM/name

if __name__=="__main__":
    mode,key,option=sys.argv[1:4]
    d=destination(key)
    if mode=="stage":
        d.mkdir()
        print(store(d/"design.json",stage_job(d,option,True)),flush=True)
    elif mode=="inputs":
        require(get(d/"design.json")==stage_job(d,get(d/"design.json")["stage"]),"changed stage")
        print(store(d/"commands.json",commands(d,option,int(sys.argv[4]),True)),flush=True)
    else:raise ValueError("unknown step")
