"""Counterfactual, direct two-stop comparison and camera-specific guidance.

The archive has no authenticated continuous rotations. A direct print match
cannot prove physical identity. Nothing here may approve a field measurement.
"""
from collections import Counter
from hashlib import sha256
from pathlib import Path
from time import perf_counter
import importlib.util
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'v20_verify/seat_rigid'))
import small_job
if __name__ == '__main__':
    small_job.start()
sys.path.insert(0,str(HERE.parent/'support_fit'))
import predict as bench
from predict import d,lab,tr,room,need,measure,ungraded,np
from geometry_v11.v21 import three_stop, next_view, guided
from geometry_v11.v20 import aimed
from geometry_v11.v20.registration import faces,leverage
from geometry_v11.v19 import burst_fast

KIND = 'v21_short_turn_dev'
ARMS = ('refine','two_first','two_direction','two_agree')


def directory(name):
    need(re.fullmatch('[a-z][a-z0-9_]{0,23}',name),'bad_label')
    root = d.ROOT/'.sim_out/v21/short_turn'/name
    need(root.resolve()==root,'alias')
    return root


def version():
    modules = {'guided','three_stop','transfer','next_view','assess',
               'support_fit','contour','gravity_profile'}
    need(all(not k.startswith('geometry_v11.v21.') or k.split('.')[2] in modules
             for k in sys.modules),'cross_import')
    prefix = 'software/host_pc/geometry_v11/v21/'
    pkg = d.ROOT/prefix
    paths = [*pkg.glob('*.py'),*[p for m in modules for p in (pkg/m).glob('*.py')],
             Path(bench.__file__), Path(__file__), bench.HERE/'score.py',
             Path(small_job.__file__),bench.V20/'center_ray/score_center.py']
    code = {k:v for k,v in lab.version().items() if not k.startswith(prefix)}
    code.update({p.relative_to(d.ROOT).as_posix():sha256(p.read_bytes()).hexdigest()
                 for p in paths})
    return code


def collect(records,cam):
    """Recreate optical links. The archive index and grade never enter the model."""
    all_views, keys, turns = {},set(),Counter()
    cost = []
    for uid,frames in lab.exposures(records,cam,budget_check=room):
        new = guided.signature(frames)
        need(keys.isdisjoint(new),'shared_exposure')
        keys |= new
        model = records[uid]
        if 'dims' in model:
            start = perf_counter()
            camera = dict(cam,width=640,height=480)
            cue = guided.target(model,camera,[])
            if cue['action']=='turn':
                shape = next_view.parse_corners_to_box(model['corners'])
                peak = next_view.rotate_box(shape,cue['delta_deg']).corners_3d()
                angle = guided.check_turn(model['corners'],peak,cam,cue)
                need(abs(angle-cue['delta_deg'])<1.e-5,'sign_mismatch')
            cost.append((perf_counter()-start)*1000.)
            turns[cue['action']] += 1
            try:
                ev = burst_fast.evidence(frames)
                all_views[uid] = guided.save(frames,model,cam,ev)
                del ev
            except measure.NUMERIC as exc:
                turns['unavailable:'+str(exc)[:50]] += 1
        del frames
    need(len(keys)==27*16 and ungraded(),'wrong_archive')
    print('advice on models',dict(turns),'P50/P90 ms',
          np.round(np.percentile(cost,[50,90]),3).tolist(),flush=True)
    return all_views


def pair_check(one,two,link):
    # Compare independent native geometries in the directly observed
    # permutation. Similar dimensions alone can never create a link.
    a = np.linalg.norm(one.corners[[1,2,4]]-one.corners[0],axis=1)
    b = np.linalg.norm(two.corners[[1,2,4]]-two.corners[0],axis=1)
    return bool(np.max(np.abs(np.log(a/b[list(link.order)])))<=np.log(1.08))


def alternatives(stations,cam):
    """One verified link per candidate. Never use an output dimension as a label."""
    graph = {k:[] for k in stations}
    keys = list(stations)
    links = faces.links(list(stations.values()))
    for link in links:
        x,y = keys[link.i],keys[link.j]
        try:
            proof = pair_check(stations[x],stations[y],link)
            angle = abs(aimed.delta(stations[x].corners,stations[y].corners,cam))
            if proof and angle>=10.:
                graph[x].append(y)
                graph[y].append(x)
        except measure.NUMERIC:
            continue
    print('distinct models with eligible direct link',sum(bool(e) for e in graph.values()),
          'direct edges',len(links),'usable edges',sum(map(len,graph.values()))//2,room(),flush=True)
    return graph


def predict(label):
    need(ungraded() and not sys.flags.no_user_site and lab.native.connect()
         and np.__version__=='2.0.2','wrong_environment')
    dest = directory(label)
    need(not dest.exists(),'use_new_run_name')
    source = version()
    models,cam = lab.reference()
    stations = collect(models,cam)
    graph = alternatives(stations,cam)
    table = {tuple(np.ravel(v.corners)):key for key,v in stations.items()}
    need(len(table)==len(stations),'identical_proposals')

    def runner(base,state,camera):
        key = table.get(tuple(np.ravel(base['corners'])))
        if not graph.get(key):
            return dict.fromkeys(ARMS[1:]),dict(eligible=0)
        anchor = stations[key].snapshot
        peers = [stations[k].snapshot for k in graph[key]]
        info = anchor.panel.p
        weights = [leverage.excess(info,t.panel.p) for t in peers]
        best = min(range(len(peers)),key=lambda i:three_stop.exposure_risk(info+weights[i]))
        options = dict(two_first=peers[0],two_direction=peers[best],two_agree=peers[best])
        result = dict.fromkeys(ARMS[1:])
        report = dict(eligible=len(peers),same_choice=bool(best==0))
        for name,v in options.items():
            try:
                pair = [anchor.panel,v.panel]
                if name=='two_agree':
                    evidence = [anchor.slope,v.slope]
                    reference = np.log(anchor.panel.spans)
                    a = np.log(leverage.solve(pair,'novelty')) - reference
                    b = np.log(leverage.solve(evidence,'novelty')) - reference
                    # Preserve directions where separate nuisance models agree.
                    # They share pixels so take only their common displacement.
                    shift = np.where(a*b>0.,np.sign(a)*np.minimum(abs(a),abs(b)),0.)
                    from geometry_v11.v20.registration import gram
                    from geometry_v11.v21.support_fit.kinematic import Pose
                    model,delta = gram.support(base,np.exp(reference+shift),camera)
                    pose = Pose.from_vertices(model['corners'])
                else:
                    pose,delta = three_stop.place(pair,base,camera)
                result[name] = pose
                report[name] = float(delta)
            except measure.NUMERIC as exc:
                report[name] = str(exc)[:64]
        return result,report

    need(ungraded() and source==version(),'changed_sources')
    bench.run(label,path=directory,source=version,arms=ARMS,runner=runner,kind=KIND)


if __name__=='__main__':
    if len(sys.argv)==2:
        predict(sys.argv[1])
    elif len(sys.argv)==3 and sys.flags.no_user_site:
        spec = importlib.util.spec_from_file_location('two_score',bench.HERE/'score.py')
        score = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(score)
        score.run(*sys.argv[1:],path=directory,source=version,arms=ARMS,kind=KIND)
    else:
        raise SystemExit('predict with label or grade with python -s and SHA-256')
