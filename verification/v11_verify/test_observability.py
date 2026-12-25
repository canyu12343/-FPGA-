"""Synthetic rectangular masks. Test what each eye could see after a turn."""
from dev_pixels import require, np
from geometry_v11.studio.observability import view


def pose(center, angle, y_angle=0., w=200., h=120.):
    p, r = np.radians([angle, y_angle])
    ax = np.array([np.cos(p), 0., np.sin(p)])
    down = np.array([-np.sin(r)*np.sin(p), np.cos(r), np.sin(r)*np.cos(p)])
    return dict(corners=np.array(center)+np.array([[-1,-1],[1,-1],[1,1],[-1,1]])@np.array([ax*w, down*h])*.5)


def main():
    cam = dict(baseline_mm=30.)
    first = view(pose([15., 0., 620.], 0.), cam)
    require(not first['common'] and first['away'] == 'right', 'single plane')
    left_only = view(pose([110., 0., 600.], 0.), cam)
    require(left_only['side']['any'] and not left_only['side']['both'] and
            abs(left_only['side']['margin_mm']+20.) < 1.e-9, 'occlusion')
    top = view(pose([0.,200.,610.], 0.), cam)
    require(top['common'] and top['angle_deg'] == 0 and top['end']['both'], 'top')
    tilted = view(pose([40.,0.,600.], 0., y_angle=28.), cam)
    require(tilted['common'] and tilted['end']['both'] and not tilted['angle_deg'], 'upper face')
    require(view(pose([0.,0.,1.], 10.), cam) is None, 'invalid depth')
    trials = suggested = 0
    for z in (480, 620, 900, 1300, 2000, 3000):
        for x in (-.17, -.09, .0, .09, .17):
            for w in (86., 160., 230., 365.):
                for angle in range(-40,41,4):
                    trials += 1
                    c = [x*z+15.,0.,z]
                    f = pose(c,angle,w=w)
                    guide = view(f,cam)
                    a,b,d,e = f["corners"]
                    u = (b-a)/w
                    eyes = np.array([[0,0,0],[30,0,0]])
                    # Independent half-space test of the vertical side planes.
                    left = ((eyes-a)@u < 0.).all()
                    right = ((eyes-b)@u > 0.).all()
                    require(guide['common']==(left or right),'incorrect common silhouette')
                    if not guide['angle_deg']:
                        continue
                    suggested += 1
                    ang = angle+(1. if guide['away']=='right' else -1.)*guide['angle_deg']
                    target = view(pose(c,ang,w=w),cam)
                    require(target["side"]["both"] and target["side"]["angle"] >= 17.9999,
                            'angle missed expected incidence')
    require(suggested > 500, "insufficient commands")
    print("PASS",trials,"poses",suggested,"suggestions at fixed visible centre")


if __name__ == "__main__":
    main()
