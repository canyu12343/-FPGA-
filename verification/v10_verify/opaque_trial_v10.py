from rig_replay_v10 import execute,BASE,Path,sys,require,np
from geometry_v10 import opaque_desk

def run(mode,which):
    require(mode in ("coverage","independent","strong","no_anchors"),"trial mode")
    def solver(arr,rec,blank,seed):
        p=np.array(seed["start"]["start"])
        obs=seed["obs"] if mode!="no_anchors" else []
        return opaque_desk.solve(arr[:2],blank,rec,p,obs,weight=64. if mode=="strong" else 12.,
                     order=int(mode!="independent"))
    execute("texture",mode,solver,[Path(__file__),Path(opaque_desk.__file__)],which)

if __name__=="__main__":run(sys.argv[1],sys.argv[2:] or BASE)

