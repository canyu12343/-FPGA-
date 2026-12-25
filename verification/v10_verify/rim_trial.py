"""Optional edge-only location. Shared timing and verification harness."""
from paired_location import run,refine,ROOT,sha,Path,pins as previous,sys,require
from geometry_v10.rim_preview import refine as rim

def pins():
    return dict(previous(),trial=sha(Path(__file__)),rim=sha(ROOT/"software/host_pc/geometry_v10/rim_preview.py"),
                profile=sha(ROOT/"software/host_pc/edge_profile_v10.py"))
def methods():return dict(local=refine,rim=rim)
if __name__=="__main__":
    if sys.argv[1]=="score":
        from score_paired_location import run as score
        score(sys.argv[2:],methods(),pins,"rim")
    else:
        for tag in sys.argv[1:]:run(tag,methods(),pins,"rim")
