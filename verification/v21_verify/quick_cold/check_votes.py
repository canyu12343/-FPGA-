"""Read E97 predictions and dev exposures only. Check every draw, not only the winner."""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent


def check():
    sys.path.insert(0,str(HERE.parents[1]/'v20_verify/seat_rigid'))
    import small_job
    small_job.start()
    sys.path.insert(0,str(HERE.parent/'support_fit'))
    from predict import lab, d, room, need, ungraded, np
    from geometry_v11.v19 import burst_fast, support_cold_fast
    from geometry_v11.v21 import plane_triples, floor_kernel
    from geometry_v11.v21.quick_cold import ground
    from geometry_v11.optics import support
    need(ungraded() and lab.native.connect() and np.__version__=='2.0.2','estimate_only')
    records,cam = lab.reference()
    score = floor_kernel.prepare()
    seen = set()
    counts = [0,0,0]
    fb = cam['fx']*cam['baseline_mm']
    for uid,frames in lab.exposures(records,cam,budget_check=room):
        need(uid==d.digest(frames) and uid not in seen and ungraded(),'wrong_input')
        seen.add(uid)
        ev = burst_fast.evidence(frames)
        for slot in range(3):
            x,y,dq,rays,ids = ground.draw(ev,slot,cam)
            good = np.flatnonzero(abs(np.linalg.det(rays[ids]))>.01)
            nominal = np.linalg.solve(rays[ids[good]],dq[ids[good],None])[:,:,0]
            size = np.linalg.norm(nominal,axis=1)
            keep = ((nominal[:,1]>.45*size) & (nominal[:,2]>.04*size)
                    & (abs(nominal[:,0])<.45*size) & (size>fb/4500.) & (size<fb/60.))
            original = nominal[keep]
            idx,fast = plane_triples.candidates(rays,dq,ids,fb)
            need(np.array_equal(idx,good[keep]),'candidate_index_change')
            def bits(a):
                return a.astype('f').view('u4')
            need(np.array_equal(bits(fast),bits(original)),'vote_coefficient_change')
            counts[slot] += len(idx)
            point = .65+.6*(y>480*.55)+.2*(abs(x-cam['cx'])>.33*640)
            tol = np.clip(.013*dq,.12,.50)
            a = ground.choose(fast,rays,dq,tol,point,score)
            b = ground.choose(original,rays,dq,tol,point,support_cold_fast.score)
            need(a==b,'different_winner')
            expected = support.seed(ev,slot,cam,numeric=support_cold_fast)
            need(np.array_equal(ground.initial(ev,slot,cam,score),expected),
                 'seed_update_changed')
        del ev, frames
    need(seen==set(records) and len(seen)==27 and ungraded() and
         lab.reference()==(records,cam),'incomplete')
    print('sets',len(seen)*3,'triples',len(seen)*3*5200,
          'kept by slot',counts,'exact winners and seeds',room())


if __name__=='__main__':
    check()
