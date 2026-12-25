"""Read-only consistency check of a complete OSC9 session. No camera or image solver."""
import argparse,hashlib,json,math,re,sys
from collections import Counter
from pathlib import Path
from contest_record_v9 import sample_id,qualify,stat,verify_sample,dump
from contest_latency_v9 import REPLY,marker,crc,U64
from contest_epipolar_v9 import ensemble
from udp_contest_v9 import Profile,CLOCK,SOURCE


def check(ok,tag):
    if not ok:raise ValueError(tag)


def same(a,b):
    return math.isclose(float(a),float(b),abs_tol=1.e-7,rel_tol=1.e-12)


def binocular_proof(r,cam):
    from surface_sparse_v9 import valid_proof
    try:
        check(valid_proof(r),"unconfirmed_location")
        p=r["plane_disp"]
        mag=math.hypot(*p)
        check(len(p)==len(r["n"])==3 and mag>0 and
              same(mag*r["plane_d"],cam["fx"]*cam["baseline_mm"]) and
              all(same(n,-v/mag) for n,v in zip(r["n"],p)) and r["support"]>=50 and
              r["sigma"]>=1/64. and r["points"]>=12,"location_support")
        if "optical" in r:
            t=r["optical"]
            u,v=t["body"],t["outer"]
            check(min(u["n"],v["n"])>=32 and min(u["error"],v["error"])>=0 and
                  same(t["effect_px"],u["dx"]-v["dx"]) and
                  same(t["se_px"],math.hypot(u["error"],v["error"])) and
                  0<t["fraction"]<=1 and t["support"]>=100 and t["sites"]>=t["elevated"],
                  "displacement_proof")
        if "phase" in r:
            t=r["phase"]
            ref=t["ring"]
            for k,x,e in (("whole","delta","sd"),("inside","inner","se")):
                if k not in t:
                    check(k=="inside" and x not in t and e not in t,"incomplete_phase")
                    continue
                a=t[k]
                check(min(a["sigma"],ref["sigma"])>=0 and min(a["n"],ref["n"])>=50 and
                      same(t[x],a["dx"]-ref["dx"]) and same(t[e],math.hypot(a["sigma"],ref["sigma"])),
                      "inconsistent_phase")
        if "match" in r:
            t=r["match"]
            check(min(t["err"],t["unc"])>=0 and -1.000001<=t["rho"]<=1.000001 and
                  same(t["confidence"],t["val"]/max(.004,t["err"])) and
                  same(t["significance"],t["avg"]/max(.1,t["unc"])),"match_proof")
    except (KeyError,TypeError,ZeroDivisionError,OverflowError) as ex:
        raise ValueError("incomplete_binocular_proof") from ex


def surface_evidence(r,cam,c):
    """The location is a visible surface, and its pixel must project from that XYZ."""
    check(math.isfinite(r["ms"]) and r["ms"]>=0 and same(r["capture_to_commit_ms"],c["commit_ms"])
          and r["end_to_end_ms"] is None,"surface_clocks")
    if r.get("detector") in ("q6_binocular_v9.5","q6_consensus_v9.6","q6_compete_v9.8"):
        check(r.get("kernel") in ("win64","reference") and
              math.isfinite(r["last_packet_to_result_ms"]) and r["last_packet_to_result_ms"]>=0,
              "surface_kernel")
        if r["found"]:
            check(r["last_packet_to_result_ms"]<=300.,"late_location")
            binocular_proof(r,cam)
            if r["detector"]=="q6_compete_v9.8":
                from surface_compete_v9 import valid_proof
                check(valid_proof(r),"missing_row_support")
                if "row_test" in r:
                    b=r["row_test"]["previous"]
                    check(b[2]<640 and b[3]<480,"row_test_bounds")
            elif r["detector"]=="q6_consensus_v9.6":
                check("row_test" not in r,"unexpected_row_test")
                from surface_consensus_v9 import valid_proof
                check(valid_proof(r),"missing_plane_confirmation")
            else:check("plane_check" not in r and "row_test" not in r,"unexpected_plane_confirmation")
    if not r["found"]:
        check(bool(r.get("reason")) and not ({"box","xyz_mm","u","v","evidence","plane_check","row_test"}&set(r)),"rejected_surface")
        return
    x0,y0,x1,y1=r["box"]
    check(0<=x0<x1<640 and 0<=y0<y1<480 and r["points"]>0 and len(r["xyz_mm"])==3 and
          all(math.isfinite(x) for x in r["xyz_mm"]) and r["xyz_mm"][2]>0,"surface_range")
    x,y,z=r["xyz_mm"]
    check(same(cam["cx"]+cam["fx"]*x/z,r["u"]) and same(cam["cy"]+cam["fy"]*y/z,r["v"]) and
          x0-.5<=r["u"]<=x1+.5 and y0-.5<=r["v"]<=y1+.5,"surface_projection")
    if r.get("detector")=="q6_surface_v9.1":
        check(r.get("evidence") in ("two_eyes_q6_ring","q6_component"),"surface_method")
        if r["evidence"]=="two_eyes_q6_ring":
            check(r["points"]>=80 and r["ring_points"]>=120 and r["separation_sigma"]>=.5 and
                  r["block_score"]>=1 and 0<=r["optical_spread_px"] and
                  r["optical_check_px"]>3.5*max(.004,r["optical_spread_px"]),"ring_support")


def box_evidence(r,by_key,policy=None,cam=None,*,local_motion=False):
    from contest_decision_v9 import POLICY,verify as verify_policy
    if policy is not None or "policy" in r or "quality" in r:
        check(r.get("policy")==POLICY and policy in (None,POLICY) and r.get("field_verified") is False,
              "measurement_policy")
    keys=[tuple(k) for k in r.get("frame_keys",())]
    check(len(keys)==r["n"] and len(keys) in (1,8) and all(k in by_key for k in keys),"burst_source")
    check([k[-1] for k in keys]==r["fingerprints"] and keys[0][3]==r["first"]
          and keys[-1][3:5]==(r["last"],r["tick"]) and keys[-1][1]==r["calib_id"],"burst_identity")
    for prev,k in zip(keys,keys[1:]):
        check(prev[:3]==k[:3] and (k[3]-prev[3])&0xffffffff==1 and
              0<(k[4]-prev[4])&U64<.09*CLOCK and
              0<by_key[k]["seconds"]-by_key[prev]["seconds"]<.09,"burst_gap")
    if local_motion or "object_motion" in r:
        from station_motion_v9 import check_receipt
        check_receipt(r,cam,required=local_motion)
    if "dimensions_mm" not in r:
        forbidden={"volume_cm3","corners_xyz_mm","corners_px","xyz_mm","image_center","range_mm","quality"}
        check(bool(r.get("reason")) and not forbidden.intersection(r),"solver_reject")
        return
    dims=r["dimensions_mm"]
    check("reason" not in r and len(dims)==3 and min(dims)>0 and all(math.isfinite(x) for x in dims) and
          same(math.prod(dims)*.001,r["volume_cm3"]),"box_units")
    if policy is not None or "policy" in r:
        check(isinstance(r.get("quality"),dict),"missing_geometry_proof")
        verify_policy(r["quality"],dims,cam)
    pts=r.get("corners_xyz_mm",())
    check(len(pts)==8 and all(len(p)==3 and all(math.isfinite(v) for v in p) and p[2]>0 for p in pts),"box_corners")
    center=[sum(row)/8 for row in zip(*pts)]
    check(math.dist(center,r["xyz_mm"])<1.e-6 and same(math.hypot(*center),r["range_mm"]),"box_center")
    edges=[math.dist(pts[0],pts[k]) for k in (1,2,4)]
    check(same(edges[0],dims[2]) and all(same(x,y) for x,y in zip(sorted(edges[1:]),sorted(dims[:2]))),"box_edges")
    for i in range(8):
        for j in range(i):
            expected=math.sqrt(sum(d*d for bit,d in zip((1,2,4),edges) if (i^j)&bit))
            check(same(math.dist(pts[i],pts[j]),expected),"box_shape")
    if cam is not None:
        def projects(point,pixel):
            x,y,z=point
            return (len(pixel)==2 and z>0. and
                    abs(cam["fx"]*x/z+cam["cx"]-pixel[0])<1.e-5 and
                    abs(cam["fy"]*y/z+cam["cy"]-pixel[1])<1.e-5)
        check(projects(center,r["image_center"]) and len(r["corners_px"])==8 and
              all(projects(p,q) for p,q in zip(pts,r["corners_px"])),"box_projection")


def processing_evidence(cfg):
    """Validate recorded hashes. Report local source drift separately from the record."""
    if cfg["format"] not in ("OSC9-4","OSC9-5"):
        check("processing" not in cfg,"old_protocol")
        return None
    from station_session_v9 import implementations,PIN
    a=cfg["processing"]
    check(cfg["mode"]=="calibrated" and cfg["source"] in ("udp_gui","udp_headless")
          and a["measurement_policy"]==cfg["measurement_policy"] and a["surface_cpp_sha256"]==PIN,
          "processing_profile")
    if cfg["format"]=="OSC9-5":
        from station_motion_v9 import MODE
        check(a.get("static_check")==MODE,"processing_motion_policy")
    else:check("static_check" not in a,"processing_unexpected_motion_policy")
    now=implementations(a["detector"],cfg["format"])
    sha_ok=lambda value:isinstance(value,str) and re.fullmatch(r"[0-9a-f]{64}",value)
    check(set(a["sources"])==set(now) and all(sha_ok(v) for v in a["sources"].values()),"processing_sources")
    check((a["location_kernel"]=="reference" and a["library_sha256"] is None) or
          (a["location_kernel"]=="win64" and sha_ok(a["library_sha256"])),"processing_kernel")
    return dict(detector=a["detector"],kernel=a["location_kernel"],local_sources_match=a["sources"]==now)


def bound(r,f,position):
    key=sample_id(f)
    c=f["certificate"]
    check(tuple(r["frame_key"])==tuple(position["frame_key"])==key and position["found"],"frame_identity")
    ack=bytes.fromhex(r["reply_hex"])
    sig,idx,token,low,end,crc16=REPLY.unpack(ack)
    check((sig,idx,token,low,end)==(b"\xa5\x3b",f["frame_id"],r["token"],c["tick"]&0xffffffff,r["end_fpga"])
          and crc16==crc(ack[:-2]),"uart_receipt")
    check(marker(idx,token,low).hex()==r["request_hex"] and r["includes_uart"] and
          (r["start_left"],r["start_dt_ticks"],r["frame"])==(c["tick"],c["dt_cyc"],idx),"uart_marker")
    d=(end-c["tick"])&U64
    adjust=max(0,c["dt_cyc"])
    check(c["commit_ticks"]<=d<=CLOCK//5 and same(1000*d/CLOCK,r["left_vsync_to_ack_ms"]) and
          same(1000*(d+adjust)/CLOCK,r["upper_ms"]) and same(position["last_packet_to_result_ms"],r["last_packet_to_xyz_ms"])
          and same(1000*(c["commit_ticks"]+adjust)/CLOCK,r["earlier_vsync_to_commit_ms"]) and
          r["end_to_end_ms"] is None,"timing_bound")
    return 1000*(d+adjust)/CLOCK


def verify(directory):
    d=Path(directory).resolve(strict=True)
    summary=json.loads((d/"summary.json").read_bytes())
    check(set(summary["sha256"])=={"profile.json","frames.jsonl","actions.jsonl"},"session_files")
    data={}
    for name,h in summary["sha256"].items():
        b=(d/name).read_bytes()
        check(hashlib.sha256(b).hexdigest()==h,name)
        data[name]=[json.loads(line) for line in b.splitlines()]
    cfg,=data["profile.json"]
    rows=data["frames.jsonl"]
    actions=data["actions.jsonl"]
    p=Profile(**cfg["profile"])
    from contest_decision_v9 import POLICY
    policy=cfg.get("measurement_policy")
    check((cfg["format"],policy) in (("OSC9-2",None),("OSC9-3",POLICY),("OSC9-4",POLICY),("OSC9-5",POLICY)) and
          (cfg["peer"],cfg["fps_clock_hz"],cfg["source"])==(list(SOURCE),CLOCK,summary["source"]),"protocol")
    check(cfg["mode"]==("calibrated" if p.calib_id else "identity") and
          len(cfg["input_hashes"])==(3 if p.calib_id else 0) and not cfg["field_accuracy_verified"],"profile")
    check(cfg["source"] in ("udp_gui","udp_headless","offline_test"),"source")
    processing=processing_evidence(cfg)
    by_key={sample_id(f):f for f in rows}
    check(len(by_key)==len(rows),"duplicate_frame_key")
    for f in rows:
        check((f["width"],f["height"],f["calib_id"],f["cfg_epoch"],f["frac"],f["flags"])==
              (640,480,p.calib_id,p.epoch,6,p.flags|1),"frame_profile")
        s=f["certificate"]
        check(0<=s["invalid"]<=s["excluded"]<=307200 and abs(f["dline"])<=1 and
              abs(s["dt_cyc"])<=min(s["line_l"],s["line_r"]) and
              min(s["line_l"],s["line_r"])>=16 and abs(s["line_l"]-s["line_r"])<=4,"frame_status")
        for label in ("alert","loc","commit"):
            ticks=s[label+"_ticks"]
            check(0<ticks<=s["commit_ticks"] and same(1000*ticks/CLOCK,s[("location" if label=="loc" else label)+"_ms"]),
                  "tick_conversion")
        if not p.calib_id:check(not s["found"] and s["global_alert"]==3 and s["sectors"]==[3]*5,"identity_metric")
    expected=qualify(rows,summary["decoder"],summary["startup"],summary["end_perf_counter_s"])
    if summary["receiver_error"]:
        expected["issues"].append(summary["receiver_error"])
        expected["passed_transport"]=False
    check(all(summary[k]==val for k,val in expected.items()),"transport_summary")
    check(0<=summary["unique_display_submissions"]<=len(rows),"render_count")
    positions,acks,checkers,boxes,saved={}, {},[],[],[]
    models=set()
    foreground=set()
    spans=[]
    foreground_manifests={}
    ids={(f["frame_id"],f["certificate"]["tick"],f["crc32"]) for f in rows}
    for r in actions:
        op=r["kind"]
        if op=="visible_surface":
            key=tuple(r["frame_key"])
            check(p.calib_id and key in by_key and key not in positions,"unattached_surface")
            if processing:
                check((r["detector"],r["kernel"])==(processing["detector"],processing["kernel"]),
                      "different_location_source")
            else:check(r.get("detector") not in ("q6_consensus_v9.6","q6_compete_v9.8"),"missing_processing_source")
            positions[key]=r
            surface_evidence(r,cfg["camera"],by_key[key]["certificate"])
        elif op=="location_bound":
            key=tuple(r["frame_key"])
            check(key in positions and key not in acks,"unattached_marker")
            acks[key]=bound(r,by_key[key],positions[key])
        elif op=="epipolar":
            check((r["frame_id"],r["tick"],r["crc32"]) in ids and r["calib_id"]==p.calib_id and
                  (not r["eligible"] or bool(p.calib_id)),"checker_source")
            checkers.append(r)
        elif op=="point":
            sample=r["sample"]
            check((sample["id"],r["tick"],r["crc32"]) in ids and 0<=sample["u"]<640 and 0<=sample["v"]<480
                  and (p.calib_id or "z_mm" not in sample),"pixel_source")
        elif op=="visible_span":
            from visible_span_v9 import verify_span
            key=tuple(r["frame_key"])
            check(key in positions and positions[key].get("found") and processing and
                  p.calib_id and cfg["format"]=="OSC9-5","span_frame")
            verify_span(r,by_key[key],cfg["camera"])
            spans.append(r)
        elif op=="box":
            check(p.calib_id and r["calib_id"]==p.calib_id and not r["field_verified"] and
                  r["n"] in (1,8) and len(r["fingerprints"])==r["n"] and
                  (r["last"],r["tick"],r["fingerprints"][-1]) in ids,"solver_source")
            box_evidence(r,by_key,policy,cfg["camera"],local_motion=cfg["format"]=="OSC9-5")
            boxes.append(r)
        elif op=="saved_foreground":
            from foreground_bundle_v9 import audit
            key=tuple(r["frame_key"])
            check(key in positions and r["directory"] not in foreground and processing and
                  processing["detector"] in ("q6_consensus_v9.6","q6_compete_v9.8"),"orphan_foreground")
            audit(d,r,positions[key],cfg,by_key[key])
            foreground.add(r["directory"])
            foreground_manifests[key]=r["sha256"]
        elif op=="saved_model":
            from contest_model_v9 import name_of,verify_bundle,fingerprint
            name=r["directory"]
            check(name not in models,"duplicate_model")
            pairs=[record for record in boxes if not record["superseded"] and "dimensions_mm" in record
                   and name==name_of(record) and fingerprint(record)==r["fit_sha256"]]
            check(bool(pairs),"orphan_model")
            verify_bundle(d,r,pairs[-1],cfg,by_key)
            models.add(name)
        elif op=="saved":
            name=r["name"]
            check(re.fullmatch(r"pair_[0-9a-f]{8}_[0-9a-f]{16}",name),"save_path")
            meta=verify_sample(d/(name+".json"))
            key=sample_id(meta)
            check(key in by_key and all(meta[k]==v for k,v in by_key[key].items()),"sample_metadata")
            if "ply" in r:
                check(p.calib_id and r["ply"]==name+".ply","ply_path")
                payload=(d/r["ply"]).read_bytes()
                check(hashlib.sha256(payload).hexdigest()==r["ply_sha256"] and
                      len(payload.split(b"end_header\n",1)[1])==r["points"]*15,"point_cloud")
            saved.append(name)
        else:check(op=="error","unrecognized_action")
    try:checker=ensemble(checkers)
    except ValueError as e:checker=dict(reason=str(e))
    check(summary["checker"]==checker,"checker_stats")
    detected=sum(r["found"] for r in positions.values())
    check(summary["surface"]["found"]==detected and summary["surface"]["attempts"]==len(positions),"surface_count")
    for k,field in (("algorithm_ms","ms"),("last_packet_to_result_ms","last_packet_to_result_ms")):
        check(summary["surface"][k]==(stat([r[field] for r in positions.values()]) if positions else None),
              "surface_statistics")
    if "two_eye_checks" in summary["surface"] or any("detector" in r for r in positions.values()):
        methods={r.get("detector") for r in positions.values()}
        check(len(methods)<=1 and methods<={"q6_surface_v9.1","q6_binocular_v9.5","q6_consensus_v9.6","q6_compete_v9.8"} and
              summary["surface"]["rejected"]==len(positions)-detected and
              summary["surface"]["two_eye_checks"]==sum(r.get("evidence")=="two_eyes_q6_ring" for r in positions.values()),
              "surface_breakdown")
    timing=summary["location_timing"]
    if timing:
        check(timing["matched"]==len(acks) and timing["attempted"]==detected and
              timing["upper_ms"]==(stat(list(acks.values())) if acks else None),"witness_count")
    else:check(not acks,"orphan_feedback")
    check(len(saved)==len(set(saved)) and set(saved)=={a.stem for a in d.glob("*.osc9")},"saved_samples")
    check(models=={p.name for p in d.glob("fit_*") if p.is_dir()},"incomplete_model")
    check(foreground=={p.name for p in d.glob("fg_*") if p.is_dir()},"incomplete_foreground")
    extra={}
    if spans:
        from visible_span_v9 import verify_saved
        confirmed=verify_saved(d,spans,positions,foreground_manifests,by_key,cfg["camera"])
        extra=dict(manual_spans=len(spans),spans_checked_against_pixels=confirmed)
    return dict(source=cfg["source"],measurement_policy=policy,calib_id=p.calib_id,complete_frames=len(rows),transport=expected["passed_transport"],
                issues=expected["issues"],saved=len(saved),models=len(models),positions=detected,timing_samples=len(acks),
                upper_ms=timing["upper_ms"] if timing else None,checker=checker,box_attempts=len(boxes),
                accepted_boxes=sum(not r["superseded"] and "dimensions_mm" in r for r in boxes),
                processing=processing,foreground_exports=len(foreground),
                location_methods=dict(Counter(r["evidence"] for r in positions.values() if r.get("evidence") and r["found"])),
                plane_confirmations=sum("plane_check" in r for r in positions.values()),
                rejected_boxes=dict(Counter(r["reason"] for r in boxes if "reason" in r and not r["superseded"])),
                superseded_boxes=sum(bool(r["superseded"]) for r in boxes),
                field_accuracy_verified=False,scope="session consistency only",**extra)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("directory",type=Path)
    r=verify(ap.parse_args().directory)
    print(dump(r))
    if not r["transport"]:sys.exit(2)
