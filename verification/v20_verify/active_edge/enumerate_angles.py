"""Enumerate decision differences before simulating any image perturbation."""
from collections import Counter
from time import perf_counter
from begin import room,start

if __name__=='__main__':
    start()
from route import p,np,cases,pair,check_landings


def sweep():
    start=perf_counter()
    counts=Counter()
    proposals=Counter()
    changes=Counter()
    stamp=[]
    first=None
    for cam,a in cases():
        room()
        for mode in (True,False):
            for offset in (0,-1,1):
                counts['setups']+=1
                try:
                    original=pair(cam,a,mode,offset)
                except ValueError:
                    original=None
                if not original:
                    continue
                state,receipt,_,prior,_=original
                counts['available']+=1
                try:
                    options=p.options(state.visits,cam,prior,state.target,mode)
                except ValueError:
                    counts['no_old_floor']+=1
                    continue
                if len(options)<2:
                    continue
                counts['choice']+=1
                old=state.target.turn
                t=perf_counter()
                metrics={ax:p.rank(state.visits,cam,options,ax) for ax in 'LWH'}
                stamp.append(1000*(perf_counter()-t)/3)
                for axis in 'LWH':
                    costs=metrics[axis]
                    base,all_max=costs[old]
                    candidates=[k for k,(x,y) in costs.items() if
                                x<base*(1.-p.EPS) and y<=all_max*(1.+1.e-12)]
                    if candidates:
                        proposals[mode,axis]+=1
                        picked,new=p.refocus(*original[:-1],axis,printed=mode)
                        assert picked.target.turn in candidates
                        assert new['next_view']==picked.target.receipt()
                        assert new['view_priority']['axes']==axis
                        if first is None:
                            first=(cam['width'],a.mean(0).round(1).tolist(),
                                   mode,axis,prior.turn,old,picked.target.turn)
                        if offset==0:
                            changes[cam['width'],mode,axis]+=1
                            counts['verified_landings']+=check_landings(picked,cam,mode)
                    else:
                        counts['preserve']+=1
    print(dict(counts),first,flush=True)
    print('all_declared_movements',dict(proposals))
    print('nominal_stops',dict(changes))
    if stamp:
        print('ms',np.percentile(stamp,[50,95,100]).round(3))
    print('seconds',round(perf_counter()-start,2),room())


if __name__=='__main__':
    sweep()
