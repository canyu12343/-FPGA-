"""Test the camera perturbation path with a sealed, nonphysical wire fixture."""
from train_io import SIM,require,Path,np,get
from test_review_v10 import replay,examples,session,blocked
from review_influence import bind,examine
from calibration_rays import lens,params
import tempfile

def pair(cam,scale):
    K=np.array([[cam["fx"],0.,cam["cx"]],[0.,cam["fy"],cam["cy"]],[0.,0.,1.]])
    P=np.column_stack((K,np.zeros(3)))
    Q=P.copy()
    Q[0,2]-=cam["d_cx"]
    Q[0,3]=-cam["fx"]*cam["baseline_mm"]*scale
    return lens(dict(K1=K,K2=K,P1=P,P2=Q,D1=np.zeros(5),D2=np.zeros(5),R1=np.eye(3),R2=np.eye(3)))

def test():
    with tempfile.TemporaryDirectory(dir=SIM) as tmp:
        base=Path(tmp)
        root=base/"fixture"
        root.mkdir()
        _,frame,lock,_=next(examples("near_vga"))
        replay(root,frame,lock,False)
        review=base/"review"
        m=session(root,review)
        cam=m["source"]["camera"]
        data=dict(shape=(640,480),calibration="fixture",nominal=pair(cam,1.),n=15,
                  trials=list(range(15)),folds=[pair(cam,1.+.001*j) for j in range(-7,8)])
        p,folds=bind(data,m["source"])
        blocked(lambda:bind(dict(data,calibration="wrong"),m["source"]),"different_raw_calibration")
        blocked(lambda:bind(dict(data,nominal=pair(cam,1.005)),m["source"]),"different_rectified_camera")
        blocked(lambda:bind(dict(data,shape=(160,120)),m["source"]),"wrong_calibration_population")
        path=review/m["results"][0]["folder"]
        original=get(path/"review.json")
        t=examine(path,p,folds,data["shape"])
        q=t["visible"]["max_centroid_shift_mm"]
        expected=.007*np.linalg.norm(original["position"]["position"]["xyz_mm"])
        require(np.isclose(q,expected,atol=1.e-6,rtol=1.e-7),"centroid risk")
        v=t["extrapolated_corners"]["axes_pct"]["worst"]
        require(np.allclose(v,[.7,.7,.7,100.*(1.007**3-1.)],atol=1.e-5,rtol=1.e-7),"volume risk")
        require(original==get(path/"review.json"),"mutated measurement")
        print("PASS archived TRAIN: 15 known baseline perturbations, binding controls, vertices, extrapolated corners")
if __name__=="__main__":test()
