"""Tie actual placed XYZ8 resources, checks and bitstreams to distinct E99 seeds."""
import argparse
from pathlib import Path
import re
from dev_pixels import ROOT,RESULTS,get,require,sha,store,stamp
from io_budget import report as windows


def module(file):
    text=file.read_text(encoding="utf8",errors="replace")
    rows=[line.strip().split("|") for line in text.splitlines() if "cloud(xyz8_v12)" in line]
    require(len(rows)==1 and rows[0][1].strip()=="+ cloud(xyz8_v12)","missing XYZ8 block")
    lut,ff,lutm,apm,drm=map(int,rows[0][2:7])
    require(lut>0 and ff>0 and not lutm and apm>0,"module not present")
    return dict(lut=lut,ff=ff,lutm=lutm,apm=apm,drm=drm,sha=sha(file))


def inspect(run):
    window=windows(run)
    row=get(RESULTS/"timing"/(run+".json"))
    root=ROOT/".sim_out/pds_v10"/run
    top="contest_board_v9"
    src=root/"src"
    d=root/"prj_tasks"
    binary=d/"pnr_1/generate_bitstream"/(top+".sbit")
    sta=row["sta"]
    require(row["epoch"]==99 and row["mode"]=="cloud_trial" and sta["seed"]==int(run[-1])
            and window["epoch"]==row["epoch"] and
            sha(root/"assembly.json")==row["sources"] and
            row["sha"]==sha(binary) and binary==Path(row["file"]) and
            sta["gray_dff_count"]==row["queue"]["count"]==24 and row["pass_internal"]
            and row["external_pass"] is None and not row["measurement_verified"],"image")
    bit=get(root/"assembly.json")
    require(bit["files"]=={f.name:sha(f) for f in src.iterdir()} and
            bit["profile"][0]["wire_id"]==row["wire_id"] and bit["epoch"]==99,"design identity")
    log=(root/"build.log").read_text(encoding="utf8",errors="replace")
    require("Adm-4096" not in log and re.search("^GBE_V9_COMPLETE\\s*$",log,re.M) and
            not re.search("^E:",log,re.M),"build log")
    clocks=sta["clocks"]
    require(set(clocks)=={"clk_27m","mac125","pix74","cam1_pclk","cam2_pclk"},"clock set")
    all_checks=[]
    for desc in clocks.values():
        expected={c+" "+k for k in ("Setup","Hold","Minimum Pulse Width") for c in ("Fast","Slow")}
        require(set(desc["checks"])==expected,"missing corner")
        for tag,check in desc["checks"].items():
            require(check["slack"]>=0 and check["endpoints"]>0 and
                    not check["violations"] and not check["total_slack"],"failed corner")
            all_checks.append((tag,check["slack"]))
    min_slack={k:min(s for t,s in all_checks if t==k) for k in sorted(expected)}
    sr=module(d/"syn_1/synthesize"/(top+".snr"))
    pr=module(d/"pnr_1/place_route"/(top+".ror"))
    return dict(run=run,receipt=window["timing"],epoch=row["epoch"],image=row["sha"],design=row["wire_id"],
                synthesis=sr,placed=pr,chip=sta["resources"],clocks=window["clocks"],
                checks=len(all_checks),worst=min_slack,unconstrained=len(sta["unconstrained"]),
                external_pass=None,hardware_verified=False)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("runs",nargs="+")
    args=p.parse_args()
    rows=[inspect(run) for run in args.runs]
    seeds={r["run"][-2:] for r in rows}
    require(len(seeds)==len(rows) and len({r["design"] for r in rows})==1,"mixed versions or repeated seed")
    for r in rows:
        print(r["run"],r["chip"],r["worst"],r["unconstrained"])
        print("XYZ8",*(r["placed"][k] for k in ("lut","ff","apm","drm")),
              "WNS",*[round(r["clocks"][k]["wns"],4) for k in
                      ("clk_27m","cam1_pclk","cam2_pclk","pix74","mac125")])
    out=RESULTS/("cloud_matrix_"+stamp()+".json")
    print(out.name,store(out,dict(rows=rows,all_seeds=seeds=={"s1","s2","s3"},
        parser=sha(Path(__file__)),windows=sha(Path(__file__).with_name("io_budget.py")))))


if __name__=="__main__":main()
