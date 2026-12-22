"""Opt-in measurement trials. Cold and fixed-plane modes remain distinct. No images, pixel arrays or ground truth.

The board's capture clock, socket clock and estimator timings remain
separate. Input eligibility is determined by its receive timestamp,
not by when an estimator finishes. Every attempted solve is included.
"""
from collections import Counter
import threading,time,json,hashlib,math,secrets
from pathlib import Path
import numpy as np
from .measure import identity
from udp_contest_v9 import CLOCK

SECONDS=15.
SCHEMA="osc9.numeric.v1"


def encoded(obj):
    return (json.dumps(obj,sort_keys=True,ensure_ascii=True,separators=(",",":"),allow_nan=False)+"\n").encode()


def digest(blob):return hashlib.sha256(blob).hexdigest()


def key(row):
    d=row["frame"]
    return tuple(d[k] for k in ("epoch","cal","generation","id","tick","crc"))


def certificate(f):
    c=f["certificate"]
    return dict(frame=identity(f),arrival=f["seconds"],skew=float(c["skew_lines"]),
       invalid=int(c["invalid"]),excluded=int(c["excluded"]),found=bool(c["found"]),
       loc_ok=bool(c["loc_ok"] and not c["loc_error"]),alert_ms=c["alert_ms"],
       loc_ms=c["location_ms"],depth_q6=c["max_q"],level=c["global_alert"])


def model(result):
    b=result.get("box")
    if b is None:return None
    dims=np.asarray(b["dims"],float)
    xyz=np.asarray(b["xyz"],float)
    v=float(b["volume_cm3"])
    r=float(b["rig_range_mm"])
    if (dims.shape!=(3,) or xyz.shape!=(3,) or not np.isfinite(np.r_[dims,xyz,v,r]).all() or
            dims[0]<dims[1] or min(dims)<=0. or xyz[2]<=0. or r<=0. or
            not math.isclose(float(np.prod(dims))*.001,v,rel_tol=1.e-6)):
        raise ValueError("unbound_dimensions")
    return dict(dims=dims.tolist(),xyz=xyz.tolist(),volume_cm3=v,distance_mm=r)


def crease_proof(edges):
    if not isinstance(edges,list) or len(edges)!=2:return False
    try:
        for r in edges:
            if (not .5<=r["blur"]<=3. or not 0.<=r["worst"]<.09 or
                    not r["margin"]>.003 or not math.isfinite(r["change"]) or
                    not math.isfinite(r["shift"])):return False
            if abs(r["shift"])>2.75:
                v=r["support"]
                if not (r["shift"]<0. and .1<r["alpha"]<.9 and v["bands"]>=3 and
                        v["wins"]>=24 and v["available"]>=v["wins"]>v["available"]*.5):
                    return False
    except (TypeError,ValueError,KeyError):return False
    return True


def percentiles(values):
    if not values:return None
    return np.percentile(values,[5,50,95],axis=0).round(5).tolist()


def summarize(receipts,rows,kind="rigid"):
    if kind not in ("rigid","refit","carton"):raise ValueError("trial mode")
    # Rate is computed on interior tick intervals. Also give absolute
    # count per real wall interval so a long initial outage is visible.
    source={key(r) for r in receipts}
    faults=[]
    if len(source)!=len(receipts) or not receipts:faults.append("missing_or_duplicate")
    if len(set(v[:3] for v in source))>1:faults.append("source_reset")
    diffs=[((b["frame"]["id"]-a["frame"]["id"])&0xffffffff,
         (int(b["frame"]["tick"])-int(a["frame"]["tick"]))&0xffffffffffffffff)
         for a,b in zip(receipts,receipts[1:])]
    ordered=bool(diffs) and all(0<d<1<<31 and .025*d*CLOCK<t<.05*d*CLOCK for d,t in diffs)
    if not ordered:faults.append("unstable_clock")
    span=sum(t for d,t in diffs)/float(CLOCK) if ordered else None
    ids=sum(d for d,t in diffs)
    accepted=[r for r in rows if r.get("eligible")]
    full=[r["box"] for r in accepted if r["kind"]==kind and r.get("box")]
    if any(key(r) not in source for r in rows):faults.append("unknown_frame")
    if len(set((r["kind"],key(r)) for r in rows))!=len(rows):faults.append("duplicate_solve")
    if any(r.get("fault") for r in rows):faults.append("worker_error")
    if any(not r["loc_ok"] for r in receipts):faults.append("locator_fault")
    if len(receipts)<2 or span is None or span<SECONDS-.25:faults.append("short_capture")
    per={}
    for k in ("fast",kind):
        seq=[r for r in rows if r["kind"]==k]
        used=[r for r in seq if r.get("eligible")]
        per[k]=dict(attempts=len(seq),published=len(used),surfaces=sum(bool(r["surface"]) for r in used),
               faults=sum(1 for r in seq if r.get("fault")),
               elapsed_ms=percentiles([r["ms"] for r in seq if "ms" in r]),
               from_rx_ms=percentiles([r["host_ms"] for r in seq if "host_ms" in r]),
               reasons=dict(Counter(r.get("reason","fault") for r in seq)))
    if not per[kind]["attempts"]:faults.append("no_solver_attempt")
    if kind in ("refit","carton"):
        seen={key(r) for r in rows if r["kind"]==kind}
        if source!=seen:faults.append("missing_outcomes")
        per[kind]["not_attempted"]=sum(r.get("skipped",False) for r in rows if r["kind"]==kind)
    if kind=="carton":
        total=per[kind]
        total["attempted"]=total["attempts"]-total["not_attempted"]
        total["full_hz"]=len(full)/SECONDS
        if not total["attempted"] and "no_solver_attempt" not in faults:faults.append("no_solver_attempt")
    return dict(faults=faults,n=len(receipts),span_s=span,board_hz=ids/span if span else None,
        complete_hz=len(diffs)/span if span else None,gaps=ids-len(diffs) if ordered else None,
        absolute_hz=len(receipts)/SECONDS,found=sum(r["found"] for r in receipts),
        max_sync=max((abs(r["skew"]) for r in receipts),default=None),
        invalid_pct=percentiles([r["invalid"]/3072. for r in receipts]),
        max_alert_ms=max((r["alert_ms"] for r in receipts),default=None),
        max_location_ms=max((r["loc_ms"] for r in receipts),default=None),
        solvers=per,full=len(full),sides=percentiles([b["dims"] for b in full]),
        volumes_cm3=percentiles([b["volume_cm3"] for b in full]),
        distances_mm=percentiles([b["distance_mm"] for b in full]))


class Window:
    def __init__(self,dest,*,clock=time.perf_counter):
        self.dest=Path(dest)
        self.clock=clock
        self.busy=False
        self.gate=threading.Lock()
        self.state=dict(status="idle",seconds=SECONDS)

    def read(self):
        with self.gate:
            if self.busy:return dict(self.state,remaining=round(max(0.,self.end-self.clock()),2))
            return dict(self.state)

    def begin(self,pipe,expected=None):
        with self.gate:
            if self.busy:return dict(ok=False,why="busy")
            gen,f,_,_=pipe.latest()
            now=self.clock()
            if not f or pipe.rx.closed or not 0<=now-f["seconds"]<.2:
                return dict(ok=False,why="missing_frames")
            self.ref=None
            if pipe.follow.active():
                self.ref=pipe.follow.trial_anchor(SECONDS)
                if not self.ref:return dict(ok=False,why="following")
            self.kind="refit" if self.ref else "rigid"
            desk=pipe.auto_desk.state() if hasattr(pipe,"auto_desk") else dict(phase="off")
            self.desk=desk["phase"]=="on"
            if self.desk:
                if self.ref or desk["seconds"]<=SECONDS+1:return dict(ok=False,why="desk_expired")
                self.ref=dict(empty=desk["empty"],revision=desk["revision"])
            elif desk["phase"]!="off":return dict(ok=False,why="desk_expired")
            if expected=="carton" and not self.desk and not self.ref:self.kind="carton"
            mode="desk" if self.desk else self.kind
            if expected is not None and expected!=mode:return dict(ok=False,why="mode_changed")
            pipe.geom.identity(f)
            self.name="trial_"+secrets.token_hex(6)
            self.started=now
            self.end=now+SECONDS
            self.state=dict(status="active",name=self.name,kind=self.kind,seconds=SECONDS,desk=self.desk)
            self.gen=gen
            self.frames=[]
            self.results=[]
            self.ongoing={}
            self.requested=set()
            self.busy=True
            return dict(self.state,ok=True)

    def start_carton(self,pipe,meta,raw):
        """Admit one actual same-frame solve, even with several identical GETs."""
        if not self.busy or self.kind!="carton":return None
        gen,ring,_,_=pipe.rx.read(self.clock())
        if gen!=meta["rx_generation"]:return None
        f=next((r for r in reversed(ring) if r["raw"] is raw and identity(r)==meta["frame"]),None)
        if f is None:return None
        slot=key(meta)
        with self.gate:
            if (not self.busy or self.kind!="carton" or slot in self.requested or
                    not self.started<=f["seconds"]<self.end):return None
            self.requested.add(slot)
            self.ongoing[("carton",slot)]=dict(kind="carton",frame=identity(f),arrival=f["seconds"],gen=gen)
        return slot

    def started_solve(self,method,g,f,slot=None):
        if not self.busy:return
        with self.gate:
            if self.busy and method in ("fast",self.kind) and self.started<=f["seconds"]<self.end:
                self.ongoing[(method,slot)]=dict(kind=method,frame=identity(f),arrival=f["seconds"],gen=g)

    def solved(self,method,valid,result=None,error=None,slot=None):
        if not self.busy:return
        with self.gate:
            obs=self.ongoing.pop((method,slot),None)
            if obs is None:return
            try:
                if error or not isinstance(result,dict):raise ValueError(error or "missing")
                if result["frame"]!=obs["frame"] or result["method"]!=method:raise ValueError("bad_identity")
                if result.get("inherited_dimensions"):raise ValueError("inherited")
                if method=="refit":
                    if (result.get("label")!="remeasured" or result.get("source_method")!="bench"
                            or result.get("inherited_dimensions") is not False
                            or result.get("empty")!=self.ref["empty"]
                            or result.get("source_frame")!=self.ref["seed"]
                            or result["depth_proof"]["cells"]<4):
                        raise ValueError("wrong_refit")
                    obs["verified_cells"]=int(result["depth_proof"]["cells"])
                if method=="carton":
                    if (result.get("inherited_dimensions") is not False or result.get("shared") is not False or
                            result.get("accuracy_verified") is not False or result.get("consensus") or
                            result.get("desk_revision") or result.get("source_frame")):
                        raise ValueError("wrong_carton")
                    obs["engine"]=str(result.get("engine","python"))[:40]
                    if "visibility" in result:
                        from .visibility import valid as valid_v,blocked
                        v=result["visibility"]
                        if (not valid_v(v) or blocked(v)!=(result["reason"]=="occluded_carton") or
                                blocked(v)==bool(result.get("box"))):raise ValueError("bad_visibility")
                        if valid:obs["visibility"]=dict(v)
                    if "guide" in result or result["reason"]=="near_surface":
                        from .surface_hint import checked as checked_hint
                        if (result.get("surface") or result.get("box") or result.get("plane") or
                                result["reason"] not in ("near_surface","occluded_carton") or
                                not checked_hint(result.get("guide")) or not result["guide"]["near"]):
                            raise ValueError("invalid_guide")
                        if valid:obs["near_samples"]=len(result["guide"]["near"])
                    if ("side_witness" in result or result.get("proposal")=="measured_side"
                            or result["reason"]=="visible_side"):
                        from .side_measure import face_record
                        w=result.get("side_witness")
                        if (not face_record(w) or result.get("box") or result.get("guide") or
                                result.get("proposal")!="measured_side" or result["reason"]!="visible_side" or
                                not result["surface"]["found"] or obs["engine"]!="native_roof" or
                                w["points"]!=result["face_support"] or
                                not np.allclose([w["span"],w["height"]],result["plane"]["observed"],
                                    atol=1.e-4,rtol=0.)):
                            raise ValueError("invalid_measured_side")
                        if valid:obs.update(proposal="measured_side",side_witness=w,face_points=w["points"])
                    if ("closure" in result or "ends" in result or result.get("proposal")=="independent_side"):
                        from .side_measure import complete_record
                        if (not complete_record(result) or
                                any(k in result for k in ("support_fit","rim_votes","exterior")) or
                                result["checks"]["foot_offset"]!=result["closure"]["contact_mm"] or
                                result["checks"]["lid_fit"]["tiles"]!=result["closure"]["tiles"] or
                                result["lid"]["rear_cells"]!=result["closure"]["rear_cells"]):
                            raise ValueError("invalid_side_proof")
                        if valid:
                            for k in ("proposal","wall","closure","return_face","ends","top_check"):
                                obs[k]=result[k]
                    elif (any(k in result for k in ("wall","support_fit","return_face","rim_votes","top_check","exterior")) or
                            result.get("box") and result.get("proposal") in ("upright_front","upright_votes")):
                        from .return_gate import direct_record,return_record
                        if (not result.get("box") or "visibility" not in result or
                                result["checks"]["foot_offset"]!=result["top_check"]["foot_mm"] or
                                not (direct_record(result) or return_record(result))):
                            raise ValueError("invalid_wall_proof")
                        if result["proposal"]=="upright_votes" and (
                                result["folds"]["tried"]!=result["support_fit"]["starts"] or
                                result["checks"]["lid_fit"]["tiles"]!=result["support_fit"]["lid_tiles"]):
                            raise ValueError("invalid_return_proof")
                        if "exterior" in result:
                            from .side_measure import exterior_ok
                            if not exterior_ok(result["exterior"]):raise ValueError("blocked_end")
                            if valid:obs["exterior"]=result["exterior"]
                        if valid:
                            obs.update(proposal=result["proposal"],wall=dict(result["wall"]))
                            for k in ("support_fit","return_face","rim_votes","top_check"):
                                if k in result:obs[k]=dict(result[k])
                    if "island" in result or result.get("proposal")=="q6_island":
                        from .island_native import valid_record
                        if not result.get("box") or not valid_record(result):
                            raise ValueError("missing_q6_witness")
                        if valid:obs.update(proposal="q6_island",island=dict(result["island"]))
                    elif valid and result.get("box") and obs["engine"]=="native_roof" and result.get("proposal")=="light":
                        obs["proposal"]="light"
                    if result.get("box"):
                        if (result["reason"]!="verified_carton" or not result.get("plane") or
                                not result["surface"]["found"] or result["face_support"]<40 or
                                result["depth_proof"]["cells"]<4 or result["lid"]["rear_cells"]<2 or
                                result["box"]["accuracy_verified"] is not False):
                            raise ValueError("missing_carton_witness")
                        if obs["engine"]=="native_roof":
                            from .roof_contract import valid_record
                            if not valid_record(result):raise ValueError("unproven_fold")
                            for k in ("roof_mode","roof_proof","crossing","stripe"):
                                if k in result:obs[k]=result[k]
                        if obs["engine"] in ("native_crease","native_roof"):
                            if "edges" in result:
                                if not crease_proof(result["edges"]):raise ValueError("bad_side_proof")
                                obs["edges"]=result["edges"]
                            else:
                                if not result.get("profile_reason"):raise ValueError("no_profile_outcome")
                                obs["profile_reason"]=str(result["profile_reason"])[:64]
                        obs.update(verified_cells=int(result["depth_proof"]["cells"]),
                                   rear_cells=int(result["lid"]["rear_cells"]),
                                   face_points=int(result["face_support"]))
                if method=="rigid":
                    if self.desk:
                        if (result.get("desk_revision")!=self.ref["revision"] or
                             result.get("empty")!=self.ref["empty"] or
                             result.get("inherited_dimensions") is not False or
                             result.get("accuracy_verified") is not False):
                            raise ValueError("changed_empty_reference")
                        obs.update(desk_revision=result["desk_revision"],empty=result["empty"])
                        if result.get("box"):
                            proof=result["depth_proof"]
                            if proof["cells"]<4 or not result.get("desk_revision"):
                                raise ValueError("missing_desk_evidence")
                            if "desk_engine" in result:
                                from .bench_record import copy_to
                                copy_to(obs,result)
                            elif result.get("fit")!="outline":
                                raise ValueError("missing_desk_evidence")
                            obs["verified_cells"]=int(proof["cells"])
                            from .bench_monitor import confirmed
                            if not confirmed(result.get("solid")):raise ValueError("missing_solid_proof")
                            obs["solid"]=dict(result["solid"])
                            obs["fit"]=result["fit"]
                    elif "desk_revision" in result:raise ValueError("mixed_measurements")
                if result.get("support") is not None:
                    proof=result["support"]
                    retry=proof["selected"]=="quality"
                    if (method!="rigid" or proof["original"]!="no_supported_fit" or
                        proof["selected"] not in ("native","quality") or retry!=bool(result.get("box"))):
                        raise ValueError("wrong_support")
                    obs["support"]=dict(original=proof["original"],selected=proof["selected"],
                            kept=int(proof["kept"]),secondary=proof["secondary"])
                    if retry:
                        from .recovery_policy import checked
                        if (not checked(result) or result["inherited_dimensions"] is not False or
                            result["single_frame"] is not True or result["accuracy_verified"] is not False):
                            raise ValueError("missing_witness")
                        obs["verified_cells"]=int(result["depth_proof"]["cells"])
                box=model(result) if valid and method==self.kind else None
                obs.update(eligible=bool(valid),surface=bool((result.get("surface") or {}).get("found")),
                   ms=float(result["ms"]),host_ms=float(result["host_ms"]),box=box,
                   reason=(str(result.get("reason") or "ok")[:72] if valid else "stale"))
                if result.get("error"):obs.update(fault=str(result["error"])[:64])
                encoded(obs)
            except Exception as exc:
                obs=dict(kind=method,frame=obs["frame"],arrival=obs["arrival"],gen=obs["gen"],
                         eligible=False,fault=error or type(exc).__name__)
            self.results.append(obs)

    def collect(self,frames,closing=False):
        if not self.busy:return
        with self.gate:
            if not self.busy:return
            self.frames.extend(certificate(f) for f in frames if self.started<=f["seconds"]<self.end)
            now=self.clock()
            if not closing and (now<self.end+.25 or (self.ongoing and now<self.end+8.)):return
            try:
                self.finish(closing)
            except Exception as exc:
                self.state=dict(status="failed",name=self.name,why=type(exc).__name__)
            self.frames=[]
            self.results=[]
            self.ongoing={}
            self.busy=False

    def finish(self,closing):
        if self.ongoing:
            for record in self.ongoing.values():
                self.results.append(dict(record,eligible=False,fault="unfinished"))
        if self.kind in ("refit","carton"):
            done={key(r) for r in self.results if r["kind"]==self.kind}
            for f in self.frames:
                if key(f) not in done:
                    self.results.append(dict(kind=self.kind,eligible=False,frame=f["frame"],arrival=f["arrival"],
                          gen=self.gen,reason="no_refit" if self.kind=="refit" else "no_carton_attempt",skipped=True))
            self.results.sort(key=lambda r:r["arrival"])
        report=summarize(self.frames,self.results,self.kind)
        if closing:report["faults"].append("interrupted")
        if any(row["gen"]!=self.gen for row in self.results):report["faults"].append("generation_change")
        if self.dest!=self.dest.resolve():raise ValueError("linked destination")
        manifest=self.dest/"start.json"
        if manifest.resolve()!=manifest:raise ValueError("linked source")
        header=digest(manifest.read_bytes())
        item=dict(version=SCHEMA,run=self.dest.name,trial=self.name,station=header,start=self.started,end=self.end,
           gen=self.gen,mode=("fixed_desk" if self.desk else "fixed_refit" if self.kind=="refit"
                               else "carton_live" if self.kind=="carton" else "cold_live"),
           reference=self.ref,
           verified_accuracy=False,frames=self.frames,attempts=self.results,report=report)
        doc=encoded(item)
        sha=digest(doc)
        path=self.dest/(self.name+".json")
        with path.open("xb") as f:f.write(doc)
        with path.with_suffix(".sha256").open("x",encoding="ascii") as f:f.write(sha+"\n")
        self.state=dict(status="done",station=self.dest.name,name=self.name,kind=self.kind,summary=report,sha=sha,desk=self.desk)
