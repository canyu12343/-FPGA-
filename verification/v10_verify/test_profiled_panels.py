"""Seven analytic gradient components vs independent central differences."""
from train_io import np,require,ROOT,SIM
from geometry_v10.profiled_panels import setup,eye_term,unpack,refine
from policy_trial import load_bank
from stereo_material import inputs

def check():
    bank=load_bank("matrix")
    errors=[]
    for k,h,arr,cam in inputs("matrix"):
        if k not in ("carton_005.npz","carton_022.npz","white_015.npz"):continue
        item=next(iter(bank[k].values()))
        seed=item["seed"]
        sc=unpack(seed["table"])
        p=np.r_[seed["start"],1.04]
        for e in (0,1):
            o=setup(arr[e],p[:6],sc,e,seed["desk"]["shift_y_px"])
            fun=lambda t:eye_term(o,t,sc,e)
            t=fun(p)
            h=np.array([.0001,.0001,1.e-6,.0001,.0001,.0001,.00002])
            num=np.array([(fun(p+d)["value"]-fun(p-d)["value"])/(2*h[i]) for i,d in enumerate(np.diag(h))])
            delta=max(abs(num-t["grad"])/np.maximum(abs(num),1.))
            errors.append(delta)
            print(k,e,float(delta),flush=True)
        r=refine(arr,seed,item["result"])
        print(k,r.get("reason",r.get("q")),flush=True)
    require(len(errors)==6 and max(errors)<.002,"wrong envelope gradient")
    print("PASS 42 derivatives",max(errors))

if __name__=="__main__":check()
