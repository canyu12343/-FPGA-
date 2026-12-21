"""Independent central differences for all seven geometric/PSF derivatives."""
from train_io import catalog,image,np,require,sha,SIM,Path,store,get
from policy_trial import load_bank
from paired_patch_v10 import set_up,loss,system
from patch_radiance_v10 import prepare,eye_loss,unpack
from stereo_material import pin

def validate(method,t,threshold):
    diag=np.diag([1.e-4,1.e-4,1.e-6,1.e-4,1.e-4,1.e-4,1.e-5])
    row=method(t)
    numeric=np.array([(method(t+h)["value"]-method(t-h)["value"])/(2.*max(h)) for h in diag])
    scale=float(max(abs(numeric-row["grad"])/(1.+abs(numeric))))
    info=row["info"]
    spec=np.linalg.eigvalsh(info)
    require(np.isfinite(info).all() and np.allclose(info,info.T,atol=1.e-6) and spec[0]>-1.e-8,"bad information")
    require(scale<threshold,"gradient discrepancy "+str(scale))
    return dict(scaled_error=scale,min_eig=float(spec[0]),max_eig=float(spec[-1]))
def run():
    bank=load_bank("vga")
    inputs,_=catalog()
    results={}
    for k in ("68","70"):
        l,r,q,c=image(inputs[k]["raw"])
        h=bank[k].get("surface",bank[k].get("edges"))
        s=h["seed"]
        p=np.array(s["start"])
        t=np.r_[p,.90]
        scene=unpack(s["table"])
        results[k]={}
        for e,im in enumerate((l,r)):
            o=prepare(im,p,scene,e,s["desk"]["shift_y_px"])
            results[k][str(e)]=validate(lambda v:eye_loss(o,v,scene,e),t,.002)
        both=set_up((l,r),s,p,50)
        results[k]["joint"]=validate(lambda v:loss(v,both),t,.0002)
        C=system(t,both)[1]
        require(np.allclose(C,C.transpose(0,2,1)) and np.min(np.linalg.eigvalsh(C))>=3.24,"bad covariance")
        print(k,results[k])
    return dict(train_only=True,physical=False,hashes=pin("vga"),test=sha(Path(__file__)),examples=results)
if __name__=="__main__":print(store(SIM/"radiance_differences_a.json",run(),True))

