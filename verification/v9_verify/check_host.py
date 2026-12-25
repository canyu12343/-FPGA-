"""Offline regression. Uses generated fixtures, recorded RTL bytes, no real holdout or camera."""
import os,sys,subprocess,hashlib,json,time
from datetime import datetime
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/"verification/board_test_kit/results_v9"
EVIDENCE={
    "test_compete":"row_vote_20261220_224955_612324.json",
    "test_desk_fit":"desk_fit_20261220_223809_605179.json",
    "build_desk":"desk_build_20261220_224754_853446.json",
    "test_desk_locator":"desk_sim_20261220_231012_436210.json",
    "surface_context":"point_layers_20261220_230111_860270.json",
    "test_area_center":"area_review_20261221_000131_579768.json",
    "temporal_report":"order_train_v9.json",
    "roi_compare":"field2_train_v9.json",
    "ideal_edges":"ideal_edges_train_v9.json",
    "ideal_top":"ideal_top_train_v9.json",
    "mixed_panel":"mixed_panel_20261220_235902_165297.json",
    "relief_field":"relief_field_20261221_002542_440685.json",
}


def signature():
    paths=[ROOT/"verification/v7_verify/test_live.py",ROOT/"verification/v7_verify/geometry/field.py",
           ROOT/".sim_out/v7/io_20261219_162239_590/hold.log",ROOT/".sim_out/v8/chain_20261219_215244_717/chain.bin",
           ROOT/".sim_out/v9/chain_20261220_114737_573/chain.bin",ROOT/".sim_out/v9/optical_train/near_vga/cases.json",
           OUT/"depth_proof_20261220_130826_941533.json"]
    paths+=list((ROOT/".sim_out/v9/depth_20261220_130023_940").glob("*/frames.wire"))
    paths+=[ROOT/".sim_out/v9/contest_20261220_145654_101/1_310_0/frames.wire",
            ROOT/".sim_out/v9/tb_contest_packet_v9_20261220_145654_740841/osc9.bin"]
    for k in ("software/host_pc","verification/v9_verify"):
        paths+=list((ROOT/k).glob("*.cpp"))
    paths+=list((ROOT/"hardware/pds_board_vga64/contest_live_v9").glob("*.v"))
    for name in ("phy_v8.v","build.ps1","build.tcl","sources.txt"):
        paths.append(ROOT/"hardware/pds_board_vga64/gbe_v9"/name)
    paths.append(ROOT/"hardware/pds_board_vga64/io_v8/phy_v8.v")
    paths.append(OUT/"phy_test_20261220_200925_670155.json")
    paths.append(OUT/"optical_meter_20261220_204543_448937.json")
    paths.append(OUT/"rect_q8_20261220_213202_711565.json")
    paths.extend(OUT/n for n in EVIDENCE.values())
    paths.extend([ROOT/".sim_out/v9/order_near_9cb0b935bcfa_A/result.json",
                  OUT/"dot/return/order_far_67423bd7bfed.json",OUT/"dot/return/field2_8006ab3f4ead.json"])
    paths.extend((ROOT/"hardware/fpga_core").glob("desk_*_v9.v"))
    paths.extend([ROOT/"hardware/fpga_core/center_xyz_v9.v",ROOT/"hardware/fpga_core/ccl_3d_locator.v",
                  OUT/"center_xyz_20261220_220346_693269.json",
                  OUT/"center_ccl_20261220_221317_151488.json"])
    for name in ("grid_lut_interp.v","remap_bilinear.v","remap_residual_v9.v"):
        paths.append(ROOT/"hardware/fpga_core"/name)
    paths+=[ROOT/"software/host_pc/contest_inspect_v9.html"]
    paths+=list((ROOT/"verification/v9_verify").glob("*.sv"))
    paths+=[ROOT/"verification/v9_verify/station.ps1",ROOT/"verification/v9_verify/osc9_worker/local_live.py"]
    for k in ("software/host_pc","verification/v9_verify","verification/teammate_field_kit","verification/sim_python"):
        paths+=list((ROOT/k).glob("*.py"))
    paths+=list((ROOT/"verification/teammate_field_kit").glob("run_*.ps1"))
    return {p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}


def run():
    out=OUT/("host_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    out.mkdir()
    print(out,flush=True)
    before=signature()
    (out/"sources.json").write_text(json.dumps(before,indent=2))
    pre=[sys.executable,"-s","-B","-X","utf8"]
    cases={name:pre+["verification/v9_verify/test_"+name+".py"] for name in
           ("geometry_v9","optics_v9","statistics_v9","visible_faces_v9","field","field_batch","live_async","workstation_osv8",
            "workstation_depth","contest_epipolar","contest_receiver","contest_station","contest_locator",
            "contest_native","pair_boundary","latency_uart","latency_slots","contest_latency","board_control","station_receipts","pin_times",
            "rigid_kernels","contest_model","contest_mesh","station_chain","contour_crosscheck","thin_surface","edge_bundle",
            "desk_registration","precision","crease_support","contest_measure","roof_pair","tangent_cuboid",
            "panel_pose","distributed_desk","face_witness","facet_tilt","surface_ops","surface_stream",
            "surface_validity","consensus","station_integrity","station_motion","face_constraints","camera_envelope",
            "io_contract","rect_grid","crease_depth","foreground","observation_layers","panel_preview",
            "position_review","temporal_order","parallax_field","visible_span","status_osc9")}
    for key,receipt in EVIDENCE.items():
        cases[key]=pre+["verification/v9_verify/"+key+".py","--check",str(OUT/receipt)]
    cases["center_xyz"]=pre+["verification/v9_verify/test_center_xyz.py","--check",
                              str(OUT/"center_xyz_20261220_220346_693269.json")]
    cases["center_ccl"]=pre+["verification/v9_verify/test_center_ccl.py","--check",
                              str(OUT/"center_ccl_20261220_221317_151488.json")]
    cases["rect_stream"]=pre+["verification/v9_verify/test_rect_stream.py","--check",
                                  str(OUT/"rect_q8_20261220_213202_711565.json")]
    cases["phy_negotiated"]=pre+["verification/v9_verify/test_phy_negotiated.py","--check",
                                  str(OUT/"phy_test_20261220_200925_670155.json")]
    cases["board_integration"]=pre+["verification/v9_verify/report_integration.py","--check"]
    for bench in ("solid_trial","support_trial"):
        cases[bench]=pre+["verification/v9_verify/"+bench+".py"]
    cases["live"]=pre+["verification/v7_verify/test_live.py",".sim_out/v7/io_20261219_162239_590/hold.log"]
    for f in sorted((ROOT/"verification/teammate_field_kit").glob("run_*.ps1")):
        cmd=["pwsh","-NoProfile","-File",str(f),"-HelpOnly"]
        if not f.name.startswith("run_3"):cmd+=["-Mode","osv8","-SwapLR"]
        cases[f.stem]=cmd
    env=dict(os.environ)
    for key in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS","NUMBA_NUM_THREADS"):
        env[key]="1"
    results={}
    for name,cmd in cases.items():
        t=time.monotonic()
        try:
            proc=subprocess.run(cmd,cwd=ROOT,env=env,capture_output=True,text=True,encoding="utf8",errors="replace",timeout=1800)
            rc=proc.returncode
            log=proc.stdout+proc.stderr
        except subprocess.TimeoutExpired as exc:
            rc=-1
            log=(exc.stdout or b"").decode(errors="replace")+(exc.stderr or b"").decode(errors="replace")+"\nTIMEOUT 1800s"
        (out/(name+".log")).write_text(log,encoding="utf8")
        token="usage:" if name.startswith("run_") else "PASS"
        ok=rc==0 and token in log and "Traceback" not in log
        results[name]=dict(ok=ok,command=cmd,seconds=round(time.monotonic()-t,2),
                           log_sha256=hashlib.sha256((out/(name+".log")).read_bytes()).hexdigest())
        print(name,ok,log[-120:].strip() if not ok else "",flush=True)
    if before!=signature():raise ValueError("sources changed during suite")
    (out/"result.json").write_text(json.dumps(results,indent=2))
    if any(not v["ok"] for v in results.values()):raise RuntimeError("regression failure")
    print("PASS",len(results),"offline tests")


if __name__=="__main__":run()
