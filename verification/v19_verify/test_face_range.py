"""Analytic plane and tape-distance oracles with no photographs or board."""
from copy import deepcopy

from dev_roll import np, require
from face_range import fit, project
from face_range_score import compare


def test():
    cam = dict(fx=600., baseline_mm=30.)
    forward = np.array([.6,0.,.8])
    right = np.array([-.8,0.,.6])
    floor = np.array([[0.,-1.,0.]])
    basis = np.linalg.svd(floor)[2][1:]
    x,y = np.meshgrid(np.arange(.1,.24,.007),np.arange(.06,.25,.01))
    rays = np.c_[x.ravel(),y.ravel(),np.ones(x.size)]
    faces=[]
    for k,(n,target) in enumerate(((forward,440.), (right,225.)),1):
        disp = (rays@n)*18000./(target+15.*n[0])
        # Each cell is independent here. Gross outliers must not rotate a
        # well-supported plane. All measurements, including outliers, count.
        disp[::23] += 11.
        for plane in (None,basis):
            item = fit(rays,disp,np.arange(len(disp)),cam,plane)
            require(abs(item["plane_mm"]-target)<.07 and np.linalg.norm(item["normal"]-n)<.0003,
                    "wrong rig origin or plane")
        faces.append(dict(item,face=k))
    pair=project(faces)
    require(all("points" not in v for v in pair),"retained 3D samples")
    # Higher projection is 440, so it receives the shorter side for min range.
    truth=[160.,100.,130.,2080.,np.linalg.norm([440.+50.,225.+80.,310.-65.])]
    halves=[pair,deepcopy(pair)]
    solution=compare(halves,truth,310.)
    require(abs(solution["delta_mm"])<.15 and solution["axes"]==3,"inconsistent upright bound")
    one=compare([h[:1] for h in halves],truth,310.)
    require(one["delta_mm"]<0. and one["axes"]==2,"hidden face invented")
    halves[1][1]["axis"]=[0.,1.,0.]
    require(compare(halves,truth,310.)["axes"]==2,"unstable plane accepted")
    require(compare([[],[]],truth,310.)["reason"]=="no_stable_pair","empty scene accepted")
    require("reason" in fit(rays[:2],disp[:2],np.arange(2),cam),"too few cells")
    print("PASS nonzero rig origin, Q6 plane fit, outliers, hidden and inconsistent faces")


if __name__=="__main__":
    test()
