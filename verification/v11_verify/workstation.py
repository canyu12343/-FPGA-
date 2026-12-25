"""Live hardware entry. Run only after routing, volatile programming and successful optical audit."""
from contextlib import nullcontext
import argparse,webbrowser


def serve(port=18613,open_view=False,seconds=0,reference=False,*,monitor=None,complement=True,workers=0,isolated=False,reader="direct",cartons=False,fast_cartons=False,legacy_rims=False,poll_cartons=False,direct_fold=False,verified_desk=False,q6_islands=False,voted_cartons=False,independent_sides=False,precision_lines=False):
    from live_binding import current,live,mi,RESULTS,stamp,store,sha,Path,time
    from geometry_v11 import dashboard,face_native,field_window,table_native,area_worker,radiometry
    from geometry_v10 import box_native_v10 as box_native
    if isolated:
        from geometry_v11 import isolated_input as bridge
        from functools import partial
        live=partial(bridge.live,reader=reader)
    elif reader!="direct":raise ValueError("select isolated input for a queued reader")
    from geometry_v11 import bench_record
    binding,geom,grid=current()
    kernels={}
    solver=None
    if precision_lines:
        if reference:raise ValueError("precision shots require the live optical path")
        from geometry_v11 import precision_view as pv
        if not pv.attach():raise RuntimeError("run prepare_station.py before --precision-lines")
        kernels["precision_lines"]=sha(pv.line_fit.native.MODULE)
        kernels["precision_area"]=sha(pv.line_fit.area.MODULE)
    if independent_sides and not voted_cartons:
        raise ValueError("--independent-sides requires --voted-cartons")
    if voted_cartons and (not fast_cartons or q6_islands or legacy_rims or direct_fold or reference):
        raise ValueError("select --fast-cartons with one full carton solver")
    if q6_islands and (not fast_cartons or legacy_rims or direct_fold or reference):
        raise ValueError("--q6-islands requires --fast-cartons and the full optical solver")
    if fast_cartons:
        if reference:raise ValueError("cannot combine --reference and --fast-cartons")
        from geometry_v11 import parcel_native,parcel_shot
        if not parcel_native.attach():raise RuntimeError("run prepare_station.py before --fast-cartons")
        solver=parcel_shot.Exposures(crease=not legacy_rims,roof=not (legacy_rims or direct_fold))
        kernels["parcel"]=sha(parcel_native.MODULE)
        if not legacy_rims:
            from geometry_v11 import crease_native
            kernels["crease"]=sha(crease_native.MODULE)
        if q6_islands:
            from geometry_v11 import island_native
            if not island_native.attach():raise RuntimeError("run prepare_station.py before --q6-islands")
            solver.single=island_native.camera
            solver.live=island_native.solve
            kernels["island"]=sha(island_native.MODULE)
        if voted_cartons:
            from geometry_v11 import return_gate,wall_native,support_vote
            if not (wall_native.attach() and support_vote.attach()):
                raise RuntimeError("run prepare_station.py before --voted-cartons")
            solver.single=solver.live=return_gate.solve
            kernels["wall"]=sha(wall_native.MODULE)
            kernels["support_vote"]=sha(support_vote.MODULE)
            if independent_sides:
                from geometry_v11 import side_measure,corner_native
                if not corner_native.attach():raise RuntimeError("run prepare_station.py before --independent-sides")
                solver.single=solver.live=side_measure.solve
                kernels["corner"]=sha(corner_native.MODULE)
    if not reference:
        if table_native.attach():kernels["table"]=sha(table_native.MODULE)
        if radiometry.attach():kernels["radiometry"]=sha(radiometry.MODULE)
        if box_native.attach():kernels["box"]=sha(box_native.MODULE)
        if geom.wire.epoch in (93,94,95,96,97,98) and face_native.attach():kernels["surface"]=sha(face_native.MODULE)
    if verified_desk and not {"table","surface","radiometry"}<=set(kernels):
        raise RuntimeError("verified desk requires native station kernels")
    dest=RESULTS/("station_"+stamp())
    dest.mkdir()
    files=[Path(__file__),*dashboard.HERE.glob("*.py"),face_native.SOURCE,*radiometry.SOURCES]
    if solver:files.append(parcel_native.SOURCE)
    if "crease" in kernels:files.extend(crease_native.SOURCES[:-1])
    if q6_islands:files.append(island_native.SOURCES[0])
    if voted_cartons:files.extend(support_vote.SOURCES[:2])
    if independent_sides:files.append(corner_native.SOURCES[0])
    if precision_lines:files.extend((*pv.line_fit.native.SOURCES,*pv.line_fit.area.SOURCES))
    files.extend(dashboard.HERE/v[0] for v in dashboard.STATIC.values())
    lanes=workers if complement and 'surface' in kernels else 0
    store(dest/"start.json",dict(lanes=lanes,carton_model=solver.engine if solver else None,stream_cartons=bool(solver and not poll_cartons),desk_evidence=bench_record.ENGINE if verified_desk else "relief_wall_v1",cartons=cartons,isolated=isolated,socket_mode=reader,binding=binding,reader=mi.version(),port=port,kernels=kernels,
          files={p.name:sha(p) for p in files},seconds=seconds,area_detector=bool(complement and "surface" in kernels)))
    print(dest.name,flush=True)
    with ((area_worker.Pool(geom,lanes) if lanes else nullcontext()) as pool,
          live(geom,grid,decoder=monitor) as rx):
        begin=time.perf_counter()
        pipe=dashboard.Pipeline(rx,geom,compiled="surface" in kernels,trial=field_window.Window(dest),
                                complement=complement,pool=pool,verified_desk=verified_desk)
        pipe.cartons=cartons
        pipe.precision_lines=precision_lines
        pipe.parcel_solver=solver
        pipe.stream_cartons=bool(solver and not poll_cartons)
        with dashboard.Server(pipe,port) as srv:
            srv.timeout=.1
            print(srv.origin,flush=True)
            pipe.start()
            if open_view:webbrowser.open(srv.origin)
            try:
                previous=begin
                while not rx.closed and not (dest/"stop").exists():
                    srv.handle_request()
                    t=time.perf_counter()
                    if seconds and t-begin>=seconds:break
                    if t-previous>=30:
                        print("frames",rx.dec.validated,"shots",pipe.n,"faults",pipe.errors,flush=True)
                        previous=t
            except KeyboardInterrupt:pass
            finally:
                pipe.close()
                elapsed=time.perf_counter()-begin
    recent=dashboard.np.array(list(pipe.latency))
    extra=dict(accepted=dict(pipe.candidates),n=len(recent))
    if len(recent):
        for j,key in enumerate(("kernel_ms","rx_to_localization_ms")):
            extra[key]=dashboard.np.percentile(recent[:,j],[50,95,100]).tolist()
    store(dest/"summary.json",dict(surface=extra,cartons=dict(srv.carton_stream.counts),tracking=dict(pipe.follow.counts),elapsed=elapsed,shots=pipe.n,errors=pipe.errors,
              sent=pipe.n_out,udp=dict(rx.dec.counts),complete=rx.dec.validated,spool=rx.details(),
              failure=rx.failure,peak=rx.high_water))
    if rx.failure:raise RuntimeError(rx.failure)
    return dest,rx.dec


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--port",type=int,default=18613)
    p.add_argument("--open",action="store_true")
    p.add_argument("--cartons",action="store_true",help="Open in same-exposure parcel mode")
    p.add_argument("--verified-desk",action="store_true",help="Independently confirm automatic desk measurements on two exposures")
    p.add_argument("--fast-cartons",action="store_true",help="Enable the native parcel solver with same-frame depth search")
    p.add_argument("--voted-cartons",action="store_true",help="Use Q6 wall votes and independent stereo checks of the return face")
    p.add_argument("--precision-lines",action="store_true",help="Independent stationary stereo normals and raw Q6 validation")
    p.add_argument("--independent-sides",action="store_true",help="Cross-check both endpoints and report a measured side separately")
    p.add_argument("--q6-islands",action="store_true",help="Retry missing optical proposals with connected Q6 support")
    p.add_argument("--direct-fold",action="store_true",help="Compare direct roof measurement only")
    p.add_argument("--legacy-rims",action="store_true",help="Compare the previous front edge estimator")
    p.add_argument("--poll-cartons",action="store_true",help="Compare sequential HTTP-triggered solves")
    p.add_argument("--seconds",type=int,default=0)
    p.add_argument("--reference",action="store_true",help="Run the original Python comparison path")
    p.add_argument("--front-only",action="store_true",help="Compare to original fast plane localization")
    p.add_argument("--workers",type=int,choices=(0,1,2),default=0,help="Isolate same-exposure localization")
    p.add_argument("--isolate-input",action="store_true",help="Separate verified UDP ingest from the UI interpreter")
    p.add_argument("--reader",choices=("direct","wide","iocp"),default="direct")
    a=p.parse_args()
    serve(a.port,a.open,a.seconds,a.reference,complement=not a.front_only,workers=a.workers,isolated=a.isolate_input,reader=a.reader,cartons=a.cartons,fast_cartons=a.fast_cartons,legacy_rims=a.legacy_rims,poll_cartons=a.poll_cartons,direct_fold=a.direct_fold,verified_desk=a.verified_desk,q6_islands=a.q6_islands,voted_cartons=a.voted_cartons,independent_sides=a.independent_sides,precision_lines=a.precision_lines)
