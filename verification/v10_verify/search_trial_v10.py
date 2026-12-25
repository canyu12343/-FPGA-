from rig_replay_v10 import execute,BASE,Path,sys,require
from geometry_v10 import desk_search,desk_lines,opaque_desk,profiled_panels

def run(mode,which):
    require(mode in ("recenter","search","both"),"trial mode")
    def solver(*args):return desk_search.trial(*args,mode)
    execute("joint",mode,solver,[Path(__file__)]+[Path(m.__file__) for m in
                        (desk_search,desk_lines,opaque_desk,profiled_panels)],which)
if __name__=="__main__":run(sys.argv[1],sys.argv[2:] or BASE)

