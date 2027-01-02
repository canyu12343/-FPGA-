"""Fixed rig, two empty checker placements, then boxes with no sheet.

All poses, distance bands and printable geometry stay in the simulator. The
two solvers see the same eight optical and measured-disparity exposures.
"""
from dataclasses import dataclass,replace
import argparse
import gc
import json
import math
import trial
from camera import B_SHORT,FOCAL,LEVELS,burst,cases,np
from geometry_v11 import measure
from geometry_v11.v21 import assess,support_sheet
from virtual_rig.geometry import default_camera,support_frame
from virtual_sheet import render

ARMS = ('native','sheet','contact')


@dataclass(frozen=True)
class Rig:
    height: float
    angle: float
    paper: float

    def put(self,item):
        # The renderer aims at the centre of a physical box. Change that aim
        # so the camera and support stay fixed for every placement at this site.
        y = (self.height-.5*item.dims[2])/item.distance
        x = math.tan(math.radians(item.offset[0]))
        # dot([x,t,1], -normal) / sqrt(1+x²+t²) = y
        theta = math.radians(self.angle)
        a,b = math.cos(theta),math.sin(theta)
        t = (-a*b+y*math.sqrt(1.-y*y+(a*a-y*y)*x*x))/(a*a-y*y)
        return replace(item,pitch=self.angle,
                       offset=(item.offset[0],math.degrees(math.atan(t))))

    def calibrate(self,width,pitch=24.):
        """Only two stereo gray pairs and declared sheet pitch enter geometry."""
        f = FOCAL[width]
        cam = default_camera(width,fx=f,fy=f,d_cx=0.,baseline_mm=B_SHORT)
        normal = support_frame(self.angle)[2]
        poses = []
        for k in (-1,1):
            pair,_ = render(cam,normal,self.height,forward_mm=self.paper,
                            lateral_mm=80.*k,yaw_deg=9.*k,pitch_mm=pitch,seed=500+k)
            poses.append(support_sheet.observe(pair,cam,24.))
        return support_sheet.combine(*poses)


NEAR,FAR = Rig(345.,27.,680.),Rig(435.,15.,1060.)


def solve(frames,cam,reference):
    boxes = {key:None for key in ARMS}
    reason = {}
    try:
        chart,meta,ev = assess.evidence(frames,cam)
    except measure.NUMERIC as exc:
        return boxes,dict(floor=str(exc)[:60])
    try:
        single = assess.nominate(cam,chart,meta,ev,{})
        boxes['native'] = assess.confirm(single,frames,cam,ev,chart)
    except measure.NUMERIC as exc:
        reason['native'] = str(exc)[:60]
    if reference is None:
        return boxes,dict(reason,reference='no_prior')
    try:
        used = reference.checked_chart(chart,meta)
        model = assess.nominate(cam,used,meta,ev,{})
    except measure.NUMERIC as exc:
        return boxes,dict(reason,sheet=str(exc)[:60])
    for arm in ARMS[1:]:
        try:
            candidate = model
            if arm=='contact':
                candidate,scale = reference.contact(model,cam)
                reason['scale'] = round(scale,7)
            # Native measured chart, not an approval by the proposed support.
            boxes[arm] = assess.confirm(candidate,frames,cam,ev,chart)
        except measure.NUMERIC as exc:
            reason[arm] = str(exc)[:60]
    return boxes,reason


def observe(item,width,profile,reference):
    frames,cam,gt = burst(item,width,profile)
    boxes,reason = solve(frames,cam,reference)
    del frames
    adverse = gt['clipped'] or gt['hidden']
    scores = {arm:trial.grade(box,gt,LEVELS[item.distance]) for arm,box in boxes.items()}
    return dict(simulation=True,metric_authorized=False,case=item.seed,width=width,
                profile=profile,adverse=adverse,reason=reason,score=scores)


def summary(rows):
    out = {}
    good = [row['score'] for row in rows if not row['adverse']]
    for arm in ARMS:
        totals = {k:sum(row[arm][k] for row in good) for k in ('model','sides','volume','five')}
        totals.update(gain=sum(row[arm]['five'] and not row['native']['five'] for row in good),
                      loss=sum(not row[arm]['five'] and row['native']['five'] for row in good),
                      false=sum(row['adverse'] and row['score'][arm]['model'] for row in rows))
        out[arm] = totals
    return dict(full=len(good),adverse=len(rows)-len(good),totals=out)


def run():
    p = argparse.ArgumentParser()
    p.add_argument('--width',type=int,choices=(640,1280))
    p.add_argument('--profile',choices=('stereo','ideal'),default='stereo')
    args = p.parse_args()
    trial.start()
    for w in ((args.width,) if args.width else (640,1280)):
        rows = []
        for group in (NEAR,FAR):
            try:
                ref = group.calibrate(w)
                errors = dict(height_bias_mm=round(ref.height-group.height,4),
                              angle_bias_deg=round(math.degrees(math.acos(np.clip(
                                  support_frame(group.angle)[2]@ref.normal,-1.,1.))),5))
            except measure.NUMERIC as exc:
                ref,errors = None,dict(refused=str(exc)[:60])
            print(json.dumps(dict(width=w,sheet=errors),allow_nan=False),flush=True)
            for sample in cases():
                if (sample.distance==500)!=(group==NEAR):
                    continue
                trial.budget()
                outcome = observe(group.put(sample),w,args.profile,ref)
                rows.append(outcome)
                print(json.dumps(outcome,allow_nan=False),flush=True)
                gc.collect()
        print(json.dumps(dict(width=w,profile=args.profile,**summary(rows),
                              peak_mib=trial.budget()),allow_nan=False),flush=True)


if __name__=='__main__':
    run()
