"""Isolated Icarus test and optional comparison with scalar summaries.

Run without options for the synthetic regression. No image, board or project
loader is imported. The optional receipts are restricted to three summary files.
"""
import argparse
from fractions import Fraction
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RTL = ROOT / "hardware/pds_board_vga64"
DUT = RTL / "contest_v19/osr2_light_guard_v19.v"
AXIS = RTL / "contest_v11/axial_support_v11.v"
TB = HERE / "light_guard_tb.sv"
REPORT = HERE / "light_guard_stats.json"
PROOFS = {
    "OSR1": "proof19_20261226_191816_224166",
    "OSR2_Guard42": "proof19_20261226_192247_169845",
}
STRESS = "contest_20261226_193214_996045"
CASES = """
clock_wrap pair_wrap black dark_dense one_eye meter_at_60 glare_below glare_at
dim_at_65 dim_above_65 host_below_33 no_axis meter_clip_below meter_clip_at
coverage_4096 coverage_4095 clear unknown_raw exact_deadline host_at_22
host_below_22 warning_at_64 sparse_23_24 contradicted_clear unobserved_alarm
right_glare after_abort e98_flat e98_blank e98_seam
""".split()
FAULTS = {
    1: "cancel_at_last producer_cancel",
    2: "launch_pixel_collision double_launch",
    3: "zero_threshold inverted_threshold reserved_threshold",
    4: ("duplicate_pair prior_capture future_capture old_launch stalled_clock "
        "backwards_clock missing_end_timeout late_commit"),
    5: "pixel_pair_mix pixel_stamp_mix",
    6: "missing_first early_eol missing_eol second_first extra_pixel",
    7: "reserved_q zero_q_support missing_q_support filled_support weak_support",
    8: "short_commit",
    9: "no_alarm stale_alarm_pair stale_alarm_time",
    10: "orphan_commit orphan_pixel reset_mid_frame",
}
FIELDS = """
pair age global sectors meter_l meter_r sum_l sum_r meter_dark dark dim glare
stereo_light axis_total axes warning danger observable supported disagreement
unknown frame_unknown
""".split()


def require(test, reason):
    if not test:
        raise ValueError(reason)


def photometry(name, w, h):
    """Independent ROI and regular sub-grid reduction using integer ratios."""
    uniform = {
        "vga_extreme": (255, 255), "black": (0, 0), "after_abort": (0, 0),
        "unobserved_alarm": (0, 0), "pair_wrap": (33, 33),
        "dark_dense": (1, 2), "one_eye": (2, 100), "meter_at_60": (59, 60),
        "host_below_33": (32, 32), "warning_at_64": (59, 59),
        "e98_blank": (2, 1), "right_glare": (120, 255),
    }
    width, height = 4*w//5, 4*h//5
    area = width*height
    full = [[v]*area for v in uniform.get(name, (80, 90))]
    sampled = [y*width+x for y in range(0, height, 4) for x in range(0, width, 4)]
    if name in ("glare_below", "glare_at"):
        full = [[34]*area for _ in range(2)]
        for i in sampled[:29 if name == "glare_below" else 30]:
            full[0][i] = 248
    if name in ("dim_at_65", "dim_above_65", "host_at_22", "host_below_22"):
        cutoff, value = {"dim_at_65": (156, 32), "dim_above_65": (157, 32),
                         "host_at_22": (160, 66), "host_below_22": (160, 65)}[name]
        full = [[0]*area for _ in range(2)]
        # Four-by-four constant blocks in row-major block order.
        for eye in full:
            for i, origin in enumerate(sampled):
                for row in range(origin, origin+4*width, width):
                    eye[row:row+4] = [value if i >= cutoff else 0]*4
    if name in ("meter_clip_below", "meter_clip_at"):
        lit = 119 if name == "meter_clip_below" else 120
        full = [[248]*lit+[2]*(area-lit), [2]*area]
    sub = [[eye[i] for i in sampled] for eye in full]
    means = [Fraction(sum(eye), len(eye)) for eye in sub]
    dark_fraction = [Fraction(sum(v < 16 for v in eye), len(eye)) for eye in sub]
    saturated = max(Fraction(sum(v >= 248 for v in eye), len(eye)) for eye in sub)
    meter_dark = all(sum(eye) < area*60 and sum(v >= 248 for v in eye) < area//32
                     for eye in full)
    return dict(meter_l=sum(full[0])//1024, meter_r=sum(full[1])//1024,
                sum_l=sum(sub[0]), sum_r=sum(sub[1]), meter_dark=int(meter_dark),
                dark=int(max(means) < 33),
                dim=int(max(means) < 22 and min(dark_fraction) > Fraction(65, 100)),
                glare=int(saturated >= Fraction(1, 8)),
                stereo_light=int(min(means) >= 33 and saturated < Fraction(1, 8)))


def expected(name, w, h):
    result = photometry(name, w, h)
    n = w*h
    per_sector = n//5
    axes = [per_sector]*5
    if name in ("black", "after_abort", "unobserved_alarm", "no_axis", "e98_blank"):
        axes = [0]*5
    if name in ("coverage_4096", "coverage_4095"):
        total = int(name.split("_")[1])
        axes = [sum(1 for i in range(total) if (i % w)*5//w == k) for k in range(5)]
    if name == "sparse_23_24":
        axes = [23, 24, 23, 24, 23]
    if name in ("e98_flat", "e98_seam"):
        # Four-pixel border on both sides. Across the seam only the vertical
        # axis agrees, excluding another four columns on each side.
        axes = [(w//5 - (4 if k in (0, 4) else 0) -
                 (4 if name == "e98_seam" and k < 2 else 0))*(h-8) for k in range(5)]
    votes = [2]*5
    warning, danger = axes.copy(), axes.copy()
    if name == "pair_wrap":
        votes = [2, 1, 0, 1, 2]
        warning, danger = [per_sector, 24, 0, 23, 24], [23, 0, 0, 0, 24]
    if name in ("clear", "host_at_22", "host_below_22"):
        votes = [0]*5
        warning, danger = [0]*5, [0]*5
    if name in ("contradicted_clear", "e98_blank"):
        votes = [0]*5
    if name == "unknown_raw":
        votes = [3]*5
    if name == "warning_at_64":
        votes, danger = [1]*5, [0]*5
    if name == "e98_seam":
        votes[0], danger[0] = 1, 0
    severity = 3 if name == "e98_blank" else max(votes)
    visible = [bool(result["stereo_light"]) and count >= 24 for count in axes]
    accepted, mismatch, unknown = [], [], []
    for i, vote in enumerate(votes):
        strength = 2 if danger[i] >= 24 else 1 if warning[i] >= 24 else 0
        accepted.append(visible[i] and vote in (1, 2) and strength >= vote)
        mismatch.append(strength > vote)
        unknown.append(not visible[i] or severity == 3 or strength != vote)
    def bits(values, width=1):
        return sum(int(v) << (i*width) for i, v in enumerate(values))
    age = n + (3 if name == "pair_wrap" else 4*w+8 if name.startswith("e98_") else 0)
    result.update(age=1350000 if name == "exact_deadline" else age,
                  sectors=bits(votes, 2), axes=bits(axes, 16), axis_total=sum(axes),
                  warning=bits(warning, 16), danger=bits(danger, 16),
                  observable=bits(visible), supported=bits(accepted),
                  disagreement=bits(mismatch), unknown=bits(unknown),
                  frame_unknown=int(any(unknown) or sum(axes) < 4096))
    result["global"] = severity
    return result


def inspect(text, w, h):
    reports, faults, result = {}, {}, None
    for line in text.splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == "REPORT":
            name = fields[1]
            require(name not in reports and len(fields) == len(FIELDS)+2, line)
            row = dict(zip(FIELDS, map(int, fields[2:]), strict=True))
            reference = expected(name, w, h)
            for field, value in reference.items():
                require(row[field] == value, f"{name} {field} RTL={row[field]} expected={value}")
            if name == "clock_wrap":
                require(row["pair"] == 0xffffffff, "full-scale ID")
            if name == "pair_wrap":
                require(row["pair"] == 0, "pair ID wrap")
            for key in ("axes", "warning", "danger"):
                row[key] = [(row[key] >> (16*i)) & 65535 for i in range(5)]
            row["sectors"] = [(row["sectors"] >> (2*i)) & 3 for i in range(5)]
            reports[name] = row
        elif fields[0] == "FAULT":
            require(len(fields) == 3 and fields[1] not in faults, line)
            faults[fields[1]] = int(fields[2])
        elif fields[0] == "DONE":
            require(result is None, "duplicate completion marker")
            result = list(map(int, fields[1:]))
    require(result is not None and result[:2] == [w, h] and result[2] > 0 and
            result[3:] == [len(reports), len(faults)], "missing or incomplete summary")
    wanted = {key: code for code, keys in FAULTS.items() for key in keys.split()}
    if w == 640:
        wanted, cases = {}, ["vga_extreme"]
    elif w == 100:
        cases = CASES
    else:
        wanted, cases = {"invalid_geometry": 3}, []
    require(faults == wanted and list(reports) == cases, "scenario inventory changed")
    return dict(width=w, height=h, cycles=result[2], reports=reports, rejections=faults)


def synthetic(tools_root):
    env = os.environ.copy()
    if tools_root:
        folder = Path(tools_root).resolve()
        env["PATH"] = os.pathsep.join([str(folder/"bin"), str(folder/"lib"), env["PATH"]])
    def tool(name):
        exe = shutil.which(name, path=env["PATH"])
        require(exe, "missing " + name)
        return exe
    def run(command, cwd):
        proc = subprocess.run(command, cwd=cwd, env=env, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True, timeout=90)
        require(proc.returncode == 0, proc.stdout[-1600:])
        return proc.stdout
    sources = (DUT, AXIS, TB, Path(__file__).resolve())
    def digests():
        return {s.name: hashlib.sha256(s.read_bytes()).hexdigest() for s in sources}
    before = digests()
    tests = []
    with tempfile.TemporaryDirectory(dir=HERE, prefix="light_guard_tmp_") as tmp:
        require(Path(tmp).resolve().parent == HERE, "unexpected test directory")
        image = Path(tmp)/"light_guard.vvp"
        for w, h in ((100, 60), (640, 480), (120, 59)):
            compile_log = run([tool("iverilog"), "-g2012", "-Wall", "-Wno-timescale",
                               "-s", "light_guard_tb", f"-Plight_guard_tb.W={w}",
                               f"-Plight_guard_tb.H={h}", "-o", str(image),
                               str(DUT), str(AXIS), str(TB)], tmp)
            require(not compile_log.strip(), compile_log)
            tests.append(inspect(run([tool("vvp"), str(image)], tmp), w, h))
    require(before == digests(), "source changed during regression")
    return dict(synthetic=True, connected_to_product=False, physical_verification=False,
                sources=before, tests=tests,
                successful_reports=sum(len(item["reports"]) for item in tests),
                rejected_scenarios=sum(len(item["rejections"]) for item in tests))


def aggregate(name):
    """Conservative bounds from rounded percentiles, without joining ranks."""
    folder = ROOT/"board_test_kit/results_v11"/name
    source = folder/"summary.json"
    require(name in PROOFS.values() and source.resolve() == source, "unexpected summary path")
    summary = json.loads(source.read_text(encoding="utf8"))
    s, serial = summary["sensor"], summary["serial"]
    n = summary["matched"]
    settings = serial["settings"]
    require(n == summary["validated"] == summary["sampled"] == serial["checked"] > 0 and
            serial["confirmed"] and settings["count"] == n and summary["hardware_matches"],
            "incomplete source summary")
    # NumPy linear p95 has at least floor(.95*(N-1))+1 values at or below it.
    at_p95 = (95*(n-1))//100+1
    def upper(value):
        return Fraction(str(value))+Fraction(1, 2_000_000)
    # The 12,288 sampled lumas form a nonnegative subset of the 196,608
    # samples behind each C1 code floor(sum / 1024) / 192.
    bounds = [min(Fraction(255), 16*(upper(s[eye]["p95"])+Fraction(1, 192)))
              for eye in ("mean_l", "mean_r")]
    paired = max(0, 2*at_p95-n) if max(bounds) < 33 else 0
    axes = {key: math.floor(3072*upper(s["axes_pct"][key])) for key in ("p95", "max")}
    sparse = at_p95 if axes["p95"] < 24 else 0
    return dict(matched=n, continuous=summary["continuous"], accuracy_verified=summary["accuracy_verified"],
                y_median=[s[k]["p50"] for k in ("mean_l", "mean_r")],
                y_p95=[s[k]["p95"] for k in ("mean_l", "mean_r")],
                exposure=[{k: row[k] for k in ("e_q4", "gain", "n")} for row in settings["settings"]],
                meter={k: settings["meter"][k] for k in ("dark", "at_ceiling", "requested")},
                severity=s["severity"], found=s["found"], trusted_pct_median=s["trusted_pct"]["p50"],
                axes_pct={k: s["axes_pct"][k] for k in ("p50", "p95", "max")},
                bounds=dict(per_eye_count_min=at_p95,
                            subset_mean_upper=[math.ceil(v*1000)/1000 for v in bounds],
                            host_dark_pairs_min=paired, axis_points_upper=axes,
                            below_24_axes_pairs_min=sparse,
                            dark_and_below_24_axes_pairs_min=max(0, sparse+paired-n),
                            below_4096_axes_pairs_min=(n if axes["max"] < 4096 else
                                                      at_p95 if axes["p95"] < 4096 else 0)))


def stress_summary():
    """Receiver and solver denominators differ. Do not infer camera settings."""
    source = ROOT/"board_test_kit/results_v11"/STRESS/"summary.json"
    require(source.resolve() == source, "unexpected station summary path")
    s = json.loads(source.read_text(encoding="utf8"))
    counts = s["totals"]
    received, analysed = counts["received"], counts["analysed"]
    require(s["complete"] == received == s["wire"]["complete"] and
            received + counts["missing"] == s["expected"] and
            0 < analysed <= received and sum(s["reasons"].values()) == analysed and
            s["solids"]["counts"]["iterations"] == analysed and
            not s["stored_images"] and not s["failure"], "inconsistent long-run summary")
    med = s["abs_skew_alert_location_commit_invalid_trusted"]["median"]
    return dict(seconds=s["seconds"], hardware_hz=s["hardware_hz"], rx_hz=s["rx_hz"],
                accuracy_verified=s["accuracy_verified"], valid_interval=s["valid_interval"],
                expected=s["expected"], missing=counts["missing"],
                reception=dict(complete=received, ccl_candidates=counts["ccl"],
                               loc_errors=counts["loc_errors"], late_alerts=counts["late_alerts"],
                               abs_skew_lines_median=med[0], trusted_pct_median=med[5]),
                analysis=dict(analysed=analysed, poor_signal=s["reasons"].get("poor_signal", 0),
                              unavailable=s["solids"]["states"].get("unavailable", 0),
                              face_hz=s["face_hz"], solid_hz=s["solid_hz"]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    default = os.environ.get("PG200_OSS", "D:/cerc01/oss-cad-suite" if os.name == "nt" else "")
    parser.add_argument("--tools-root", default=default)
    parser.add_argument("--proofs", action="store_true",
                        help="Read two fixed proof summaries and one station summary.")
    parser.add_argument("--record", action="store_true",
                        help="Create light_guard_stats.json only if absent.")
    args = parser.parse_args()
    result = dict(regression=synthetic(args.tools_root))
    if args.proofs:
        result["aggregate_only"] = {key: aggregate(value) for key, value in PROOFS.items()}
        result["aggregate_only"]["station_pressure"] = stress_summary()
    if args.record:
        with REPORT.open("x", encoding="utf8", newline="\n") as stream:
            json.dump(result, stream, indent=2, sort_keys=True, allow_nan=False)
            stream.write("\n")
    elif REPORT.is_file():
        saved = json.loads(REPORT.read_text(encoding="utf8"))
        require(all(saved.get(k) == v for k, v in result.items()), "saved regression differs")
    print("PASS light_guard", result["regression"]["successful_reports"], "reports,",
          result["regression"]["rejected_scenarios"], "rejections,",
          len(result.get("aggregate_only", {})), "scalar summaries")


if __name__ == "__main__":
    main()
