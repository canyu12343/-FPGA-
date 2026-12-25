"""Make an isolated octet 720p timing candidate from exact qualified input bytes.

The only functional change is replacing the component locator. V7_CHECK
connects extra passive statistics for the simulator. The original wrapper,
PLL, config, constraints and placement recipe remain unchanged.
"""
from qualified_core import staged,config,inputs,BASE,ROOT,sha,json,Path,require,sys,re
from datetime import datetime
import hashlib,csv
GOLD="20261221_110711_585"
HERE=Path(__file__).resolve().parent
CCL="hardware/fpga_core/ccl_3d_locator.v"
TOP="hardware/fpga_sys/stereo_vision_top.v"
CORE=ROOT/"hardware/fpga_core"

def write(p,v):
    p.parent.mkdir(parents=True,exist_ok=True)
    with p.open("xb") as fp:fp.write(v)

def artifact(n):
    require(re.fullmatch(r"\d{8}_\d{6}_\d{3}",n),"HD id")
    d=BASE/n
    require(d.resolve()==d,"unexpected folder")
    return d

def once(data,a,b):
    a=a.encode()
    require(data.count(a)==1,a[:24])
    return data.replace(a,b.encode())

def locator():
    a=(CORE/"frontier_ccl_v10.v").read_bytes()
    b=(CORE/"frontier_locator_v10.v").read_bytes()
    return a+b"\n"+once(b,"module frontier_locator_v10 #(","module ccl_3d_locator #(")

def ports(s):
    return once(once(s,"output wire        loc_ccl_done,", """output wire        loc_ccl_done,
    \u0060ifdef V7_CHECK
    output wire [19:0] check_regions,check_pop,check_big,
    output wire [31:0] check_checksum,
    \u0060endif"""),"    ccl_3d_locator #(","""    \u0060ifdef V7_CHECK
    assign check_pop=loc_fg_u;
    assign check_big=loc_area_u;
    \u0060endif
    ccl_3d_locator #(""")

def design(d):
    staged(GOLD)
    src=BASE/GOLD/"src"
    template=config()["recipe"]
    names=sorted(set(template["files"])|{"production_config_v7.json","production_config.tcl",
        "hardware/pds_championship/championship_v5.fdc","build_v7.tcl"})
    files={n:(src/n).read_bytes() for n in names}
    files["build_v7.tcl"]=files["build_v7.tcl"].replace(src.as_posix().encode(),(d/"src").as_posix().encode())
    files[CCL]=locator()
    files[TOP]=once(ports(files[TOP]),".out_area(loc_area_u),","""
        \u0060ifdef V7_CHECK
        .out_components(check_regions),.out_stat_crc(check_checksum),
        \u0060endif
        .out_area(loc_area_u),""")
    return files

def strategy(n,ps,j):
    require(8500<=ps<=11000 and 1<=j<=3,"bad parameters")
    return dict(run=n,seeds=[j],period_ps=ps,grid=True,curve=True,design="octet",vertical=False,
                fanout=32,remap_store=False,frontier=True,source=GOLD,stage=sha(Path(__file__)))

def check(n):
    d=artifact(n)
    meta=json.loads((d/"strategy.json").read_bytes())
    require(meta==strategy(n,meta["period_ps"],meta["seeds"][0]),"strategy mismatch")
    files=design(d)
    require(all((d/"src"/name).read_bytes()==v for name,v in files.items()),"staged source changed")
    with (d/"sources.csv").open(encoding="utf-8-sig") as f:
        actual=list(csv.DictReader(f))
    require(len(actual)==len(files) and {Path(r["Path"]).resolve() for r in actual}==
            {d/"src"/name for name in files},"wrong membership")
    result=inputs(d)
    require(result["build_normalized"]==config()["recipe"]["normalized_build"],"changed commands")
    for k,h in config()["recipe"]["files"].items():
        require((result[k]!=h)==(k in (CCL,TOP)),"unexpected change "+k)
    return meta

def stage(period,seed):
    n=datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
    d=artifact(n)
    print(n,flush=True)
    meta=strategy(n,int(period),int(seed))
    files=design(d)
    d.mkdir()
    with (d/"sources.csv").open("x",encoding="utf-8-sig",newline="") as f:
        w=csv.writer(f,quoting=csv.QUOTE_ALL)
        w.writerow(("Algorithm","Hash","Path"))
        for name,b in files.items():
            p=d/"src"/name
            write(p,b)
            w.writerow(("SHA256",sha(p).upper(),str(p)))
    write(d/"strategy.json",json.dumps(meta,sort_keys=True,indent=2).encode())
    check(n)
    print("VERIFIED",n)

if __name__=="__main__":
    if len(sys.argv)==2:print(check(sys.argv[1]))
    else:stage(*sys.argv[1:])
