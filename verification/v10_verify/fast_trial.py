"""Alternating replay of complete local search and guarded stereo rims."""
from rim_trial import run,ROOT,sha,Path,pins as previous,sys,refine,rim
from geometry_v10.fast_location import refine as fast

def pins():
    return dict(previous(),guard_test=sha(Path(__file__)),guard=sha(ROOT/"software/host_pc/geometry_v10/fast_location.py"))
def methods():return dict(local=refine,rim=rim,fast=fast)
if __name__=="__main__":
    if sys.argv[1]=="score":
        from score_paired_location import run as score
        score(sys.argv[2:],methods(),pins,"fast")
    else:
        for tag in sys.argv[1:]:run(tag,methods(),pins,"fast")
