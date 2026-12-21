from rig_replay_v10 import execute,BASE,Path,sys,require,np
from geometry_v10 import desk_lines,opaque_desk,profiled_panels

def run(mode,which):
    require(mode in ("observed","smooth"),"trial mode")
    def solver(arr,rec,blank,seed):
        p=np.array(seed["start"]["start"])
        return desk_lines.solve(arr[:2],blank,rec,p,seed["obs"],kernel=mode)
    execute("profile",mode,solver,[Path(__file__)]+[Path(m.__file__) for m in
                                     (desk_lines,opaque_desk,profiled_panels)],which)

if __name__=="__main__":run(sys.argv[1],sys.argv[2:] or BASE)

