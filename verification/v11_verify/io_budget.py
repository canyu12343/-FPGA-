"""Pin windows from a routed image, without claiming board timing closure."""
import argparse
import re
from dev_pixels import ROOT, RESULTS, get, sha, stamp, require, store

TIMING = "prj_tasks/pnr_1/report_timing/contest_board_v9.rtr"
CORNERS = ("SLOW", "FAST")
# Accept the exact reporting format used by this tool version. Fail on a new
# format instead of silently skipping negative values, corners or DDR edges.
ROW = re.compile(r"^\s*(\w+)\s+(\S+)\s+(-?[\d.]+)\s+\(([rf])\)\s+"
                 r"(SLOW|FAST)\s+(-?[\d.]+)\s+\(([rf])\)\s+\5(?:\s+(\w+))?\s*$")


def read_table(block):
    d = {}
    for line in block.splitlines():
        item = ROW.fullmatch(line)
        if not item:
            continue
        ref, pin, a, sa, corner, b, sb, source = item.groups()
        key = (ref, pin, corner, source or "")
        require(key not in d, "duplicate pad report")
        d[key] = (float(a), float(b), sa+sb)
    return d


def report(run):
    require(re.fullmatch(r"(?:axial|cloud)_\d{8}_\d{6}_\d{6}_s[123]", run), "run")
    path = RESULTS/"timing"/(run+".json")
    route = get(path)
    sta = route["sta"]
    epoch = 99 if run.startswith("cloud_") else 98
    require(route["run"] == run and route["epoch"] == epoch and route["pass_internal"] and
            not route["external_pass"] and not route["measurement_verified"], "configuration")
    directory = ROOT/".sim_out/pds_v10"/run
    return dict(run=run, epoch=epoch, profile=route["profile"], timing=sha(path),
                **windows(directory, sta))


def windows(directory, sta):
    """Decode immutable pad evidence. The caller owns the run and bitstream checks."""
    for name, check in sta["files"].items():
        p = directory/name
        require(p.resolve()==p and p.is_relative_to(directory) and sha(p)==check, "implementation drift")
    require(TIMING in sta["files"], "missing timing report")
    text = (directory/TIMING).read_text(encoding="utf8", errors="replace")
    require(text.count("Input Ports Setup/Hold")==text.count("Output Ports Clock-to-out")==1, "tables")
    body = text.split("Input Ports Setup/Hold")[1]
    ip, op = body.split("Output Ports Clock-to-out")
    inputs, outputs = read_table(ip), read_table(op)
    dvp = {}
    for n in (1, 2):
        ref = f"cam{n}_pclk"
        period = sta["clocks"][ref]["period"]
        lines = [f"cam{n}_"+s for s in ["href","vsync"]+[f"data[{k}]" for k in range(8)]]
        require(set(lines) <= set(sta["unconstrained"]) and 17.85 < period < 17.86, "unexpected DVP")
        for p in lines:
            a = {}
            for corner in CORNERS:
                su, hold, edges = inputs[(ref,p,corner,"")]
                require(edges=="rr", "changed sampling edge")
                a[corner] = dict(setup=su, hold=hold)
            dvp[p] = a
    require(len(dvp)==20, "pin roster")
    remaining = sorted(set(sta["unconstrained"])-set(dvp))
    require(set(remaining) == {"hd_scl","hd_sda","i2c_sda[1]","i2c_sda[2]","key","mdio","rstn","uart_rx"},
            "external input list changed")
    worst = {}
    for key in ("setup","hold"):
        val, pin, corner = max((samples[c][key], p, c) for p,samples in dvp.items() for c in CORNERS)
        worst[key] = dict(required_ns=val, pin=pin, corner=corner)
    out = {}
    for corner in CORNERS:
        tx = {}
        for p in ["txc","txctl"]+[f"txd[{k}]" for k in range(4)]:
            mx,mn,e = outputs[("clk_27m",p,corner,"mac125")]
            require(mx >= mn and e=="rf", "DDR reference")
            tx[p] = dict(max_r=mx, min_f=mn)
        # The largest minus smallest arrival among unrelated extrema is
        # NOT actual simultaneously observed skew, or a PHY specification.
        rest = [v for p,v in tx.items() if p!="txc"]
        out[corner] = dict(values_ns=tx,
            latest_data_minus_earliest_clock_ns=round(max(d["max_r"] for d in rest)-tx["txc"]["min_f"],5),
            earliest_data_minus_latest_clock_ns=round(min(d["min_f"] for d in rest)-tx["txc"]["max_r"],5))
    return dict(rtr=sta["files"][TIMING], worst=worst, dvp=dvp, control=remaining,
                tx=out, external_pass=False, phase_known=False,
                clocks={c: dict(wns=v["wns"], max_mhz=v["fmax"]) for c,v in sta["clocks"].items()})


def main():
    p = argparse.ArgumentParser()
    p.add_argument("runs", nargs=3)
    data = [report(run) for run in p.parse_args().runs]
    require({i["run"][-2:] for i in data}=={"s1","s2","s3"}, "need all seeds")
    require(len({(i["epoch"],i["profile"]) for i in data})==1, "mixed image families")
    for row in data:
        print(row["run"], row["worst"])
        print("TX C2O envelope", [[s["earliest_data_minus_latest_clock_ns"],
                                   s["latest_data_minus_earliest_clock_ns"]] for s in row["tx"].values()])
    path = RESULTS/("windows_"+stamp()+".json")
    print(path.name,store(path,dict(files=data,parser=sha(ROOT/"verification/v11_verify/io_budget.py"))))


if __name__ == "__main__":
    main()
