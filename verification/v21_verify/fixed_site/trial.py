"""Cross-fit background, sealed E97. The scorer and estimator never coexist."""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'v20_verify/seat_rigid'))
import small_job

if __name__ == '__main__':
    small_job.start()

sys.path.insert(0,str(HERE.parent))
from field_profile import trial as base
from field_profile.trial import d,lab,room,need,ungraded,np
from geometry_v11.v21 import fixed_site
from geometry_v11.joint import lines


def version():
    return base.version((Path(__file__),),('paired_cold','fixed_site'))


def fit(label):
    need(ungraded() and lab.native.connect(),'estimator_only')
    models,cam = lab.reference()
    source = version()
    gallery = {}
    for uid,frames in lab.exposures(models,cam,budget_check=room):
        item = fixed_site.context(frames,dict(cam,width=640,height=480))
        need(uid not in gallery and ungraded() and d.digest(frames)==uid,'bad_window')
        gallery[uid] = item
        del frames
    need(source==version() and len(gallery)==27, 'changed_gallery')
    print('gallery ready',room(),flush=True)

    def standalone(frames,camera):
        key = d.digest(frames)
        need(key in gallery,'missing_window')
        # The runner never gets a historic model, scene identity or grade.
        pool = tuple(v for k,v in gallery.items() if k!=key)
        return fixed_site.evaluate(frames,camera,pool=pool)

    base.acquire(label,runner=standalone,source=version)


def report(label,digest):
    _,doc = base.check(label,digest,version)
    _,cam = lab.reference()
    overlaps = []
    for row in doc['rows'].values():
        old = row['refine']
        if 'dims' not in old:
            continue
        xywh = row['audit'].get('xywh')
        if not xywh:
            overlaps.append(0.)
            continue
        uv = lines.projection(np.asarray(old['corners']),cam)[0]
        a,b = uv.min(0),uv.max(0)
        x,y,w,h = xywh
        area = np.maximum(0., np.minimum(b,[x+w,y+h])-np.maximum(a,[x,y])).prod()
        overlaps.append(float(area/((b-a).prod()+w*h-area)))
    print('regions /27',sum('xywh' in r['audit'] for r in doc['rows'].values()),
          'archived IoU incl misses',len(overlaps),round(float(np.median(overlaps)),3),
          '>.7',sum(z>.7 for z in overlaps))
    base.report(label,digest,source=version)


if __name__=='__main__':
    if len(sys.argv)==2:
        fit(sys.argv[1])
    elif len(sys.argv)==3 and sys.flags.no_user_site:
        report(*sys.argv[1:])
    else:
        raise SystemExit('predict with fresh run label; score using python -s and SHA-256')
