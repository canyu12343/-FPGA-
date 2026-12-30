"""Optimistic line leverage computed on the nominal 720p corners, not on labels.

Grant exact floor, exact roll and both endpoints of every vertical, including
the back. Preserve a 0.25 px standard deviation at each independent endpoint.
Derivatives at a measured edge can differ. This is a design calculation.
"""
import json
import math
from hashlib import sha256
from pathlib import Path
from diagnose import PARENT, SEAL


def plan():
    root = Path(__file__).resolve().parents[3]
    file = root/'.sim_out/v20/in_motion'/PARENT/'counterfactual.json'
    if file.resolve() != file or not 64 <= file.stat().st_size < 1 << 20:
        raise ValueError('missing synthetic receipt')
    body = file.read_bytes()
    if sha256(body).hexdigest() != SEAL:
        raise ValueError('wrong automatic trigger')
    receipt = json.loads(body)
    if not receipt['synthetic'] or receipt['identity'] or receipt['publish']:
        raise ValueError('not synthetic')
    book = json.loads(receipt['arms']['rescue']['frozen'])
    data = book['fits']['linked']
    if not book['diagnostic_only'] or data['reason'] != 'ok' or len(data['candidates']) != 3:
        raise ValueError('incompatible fit')
    return book['cam'], data['candidates']


def information(cam, box, eye, std=.25):
    p = box['corners']
    h = math.dist(p[0], p[1])
    g = [(v-u)/h for u,v in zip(*p[:2])]
    if g[1] >= -.72:
        raise ValueError('missing upright')
    center = [sum(c)/8 for c in zip(*p)]
    height = h/2 - sum(a*b for a,b in zip(center,g))
    z = g[2]/g[1]
    fx,fy = cam['fx'],cam['fy']
    slope = -g[1]*fx*cam['baseline_mm']/height
    line_info = []
    for j in range(0,8,2):
        (x,y),(u,v) = [((a-eye*cam['baseline_mm'])/c,b/c) for a,b,c in p[j:j+2]]
        a = (u-x)/(v-y)
        k = x - a*y
        # Delta(a + k*z) from a horizontal endpoint error, no roll
        # or floor uncertainty. Retain the intercept/slope covariance.
        sd = std*math.hypot(1-z*y, 1-z*v)/(fx*abs(v-y))
        line_info.append((k/sd)**2)
    return slope, sum(line_info)


def audit(cam, boxes):
    rows = {}
    for eye,name in enumerate(('left','right')):
        slopes, info = zip(*(information(cam,box,eye) for box in boxes))
        if max(slopes)-min(slopes) > 1.e-5 or min(slopes) <= 0. or min(info) <= 0.:
            raise ValueError('not a common plane')
        sigma = slopes[0]/math.sqrt(sum(info))
        rows[name] = dict(all_px=sigma,
                         worst_drop_px=slopes[0]/math.sqrt(sum(info)-max(info)),
                         target_endpoint_px=.25*.10/sigma)
    return dict(registered=SEAL, diagnostic_only=True, synthetic=True, estimates=rows)


if __name__ == '__main__':
    print(json.dumps(audit(*plan()), allow_nan=False))
