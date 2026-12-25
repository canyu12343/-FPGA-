"""Replay only Parcel TRAIN left/right through the *qualified* 720p core.

Preserve the measured output luma of both eyes, Q6, confidence and refine bits.
No geometry labels are presented to either the simulator or the estimator.
"""
from train_io import ROOT,SIM,OUT,stamp,sha,store,get,np,require,Path,sys
from qualified_core import config,staged
from paired_modes import pairs
from frame_check import verify
import re, shutil, zlib, hashlib
HERE=Path(__file__).parent
REF='A3_20261221_110713_673'
WH=1280*720
COUNT=84
def driver(s):
    def change(a,b):
        nonlocal s
        require(s.count(a)==1,"driver anchor "+a)
        s=s.replace(a,b)
    change('    uint64_t total_cycles = 0;',r'''    if (argc!=3) return 4;
    char path[2048];
    static uint8_t in[2*NPIX], out[6*NPIX];
    uint64_t total_cycles = 0;''')
    change('        dut->in_frame_id = f;',r'''        snprintf(path,sizeof(path),"%s/lr_%03d.bin",argv[2],f);
        FILE *file=fopen(path,"rb");
        if(!file || fread(in,1,sizeof(in),file)!=sizeof(in) || fgetc(file)!=EOF || fclose(file)!=0) return 5;
        memset(out,0,sizeof(out));
        dut->in_frame_id = f;''')
    first=s.index('            const int xr=')
    end=s.index('            dut->clk=0;',first)
    change(s[first:end],'''            dut->cam_left_raw=pending ? in[idx] : 0;
            dut->cam_right_raw=pending ? in[NPIX+idx] : 0;
''')
    change('                crc ^= dut->out_ref_disp_q6;',r'''                if(rx_ref>=NPIX) return 6;
                out[rx_ref]=dut->out_ref_luma;
                out[NPIX+rx_ref]=dut->out_ref_right_luma;
                out[2*NPIX+2*rx_ref]=uint8_t(dut->out_ref_disp_q6);
                out[2*NPIX+2*rx_ref+1]=uint8_t(dut->out_ref_disp_q6>>8);
                out[4*NPIX+rx_ref]=dut->out_ref_conf;
                out[5*NPIX+rx_ref]=dut->out_ref_refined;
                crc ^= dut->out_ref_disp_q6;''')
    change('            saw_loc+=dut->loc_valid;',r'''            if(dut->loc_valid) {
                printf("locator=%d valid=%u error=%u mask=%u x0=%u y0=%u x1=%u y1=%u X=%d Y=%d Z=%d\n",
                        f,dut->loc_result_valid,dut->loc_frame_error,dut->loc_obj_valid,
                        dut->loc_x0,dut->loc_y0,dut->loc_x1,dut->loc_y1,
                        int32_t(dut->loc_x_mm),int32_t(dut->loc_y_mm),int32_t(dut->loc_z_mm));
            }
            saw_loc+=dut->loc_valid;''')
    change('        if(!ok){fail++;break;}',r'''        if(!ok){fail++;break;}
        snprintf(path,sizeof(path),"%s/depth_%03d.bin",argv[2],f);
        file=fopen(path,"wb");
        if(!file || fwrite(out,1,sizeof(out),file)!=sizeof(out) || fclose(file)!=0) return 7;''')
    return s.encode()

def rows():
    first=last=None
    for k,h,(l,r,q,c),cam in pairs():
        if l.shape!=(720,1280):continue
        require(l.dtype==r.dtype==np.uint8 and r.shape==l.shape,"left/right format")
        data=l.tobytes()+r.tobytes()
        rec=(dict(key=k,src=h,cam=cam),data)
        yield rec
        if first is None:first=rec
        last=rec
    for n,value in enumerate((0,255)):
        yield dict(control='uniform',value=value),bytes([value])*(2*WH)
    yield dict(control='repeat',original=1),first[1]
    yield dict(control='repeat',original=80),last[1]

def index(folder,write=False):
    recs=[]
    for f,(row,raw) in enumerate(rows(),1):
        p=folder/f"lr_{f:03d}.bin"
        if write:
            with p.open('xb') as w:w.write(raw)
        require(p.read_bytes()==raw,"left/right changed")
        recs.append(dict(frame=f,sha=sha(p),**row))
    require(len(recs)==COUNT and len({r['sha'] for r in recs[:80]})==80,"roster count")
    return recs

def approved():
    ref=OUT/REF
    result=verify(ref)
    staged(result["pnr_run"])
    rtl=(ref/"compiled.txt").read_text(encoding="utf-8-sig").splitlines()
    recipe=config()['recipe']
    unused={"hardware/pds_championship/championship_v6_wrap.v","hardware/fpga_sys/udp_v5_framer.v","hardware/fpga_sys/static_pair_accum_v6.v"}
    require(len(rtl)==23 and set(rtl)==set(recipe["files"])-unused,"source list")
    params=(ref/"swap1_II1_params.txt").read_text(encoding="utf-8-sig").splitlines()
    require(params==["-G%s=%s"%(k,v) for k,v in dict(get(SIM/REF/"src/production_config_v7.json"),FB_MODE_II2=0).items()]
            and set(params)=={"-G%s=%s"%(k,v) for k,v in recipe["configuration"].items()},"param list")
    return dict(recipe=config()['recipe_hash'],rtl={key:recipe['files'][key] for key in rtl},params=params,
                driver=hashlib.sha256(driver((SIM/REF/"src/sim_720p_verilator_v7.cpp").read_text())).hexdigest(),
                sources={p.name:sha(p) for p in (Path(__file__),HERE/"run_rtl_pairs.ps1",HERE/"paired_modes.py")})

def checked_run(name):
    require(re.fullmatch(r"rtl_pairs_\d{8}_\d{6}_\d{3}",name),"run ID")
    return SIM/name

def files(d,create=False):
    settings=approved()
    for key,want in settings["rtl"].items():
        p=d/"src"/key
        if create:
            p.parent.mkdir(exist_ok=True,parents=True)
            shutil.copyfile(SIM/REF/"src"/key,p)
        require(sha(p)==want,"design changed")
    cpp=d/"src/driver.cpp"
    if create:
        with cpp.open("xb") as w:w.write(driver((SIM/REF/"src/sim_720p_verilator_v7.cpp").read_text()))
    require(sha(cpp)==settings["driver"],"scoreboard changed")
    return dict(settings,train_only=True,physical=False,rows=index(d,create))

if __name__=="__main__":
    d=checked_run(sys.argv[1])
    if len(sys.argv)==2:
        d.mkdir()
        print(store(d/"index.json",files(d,True)),flush=True)
    else:
        from rtl_replay_check import check
        print(check(d))
