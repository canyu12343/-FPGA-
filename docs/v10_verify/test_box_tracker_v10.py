"""Temporal safety for the live VGA viewer. Analytic pinhole cuboids, no camera."""
from box_fixture_v10 import render,bf,np
from geometry_v10 import box_tracker_v10 as bt
import time, json

def closed(f):return bool(f is not None and f['side'] and f['side']['back'])
def check_q6(f,q):
    if not f:return
    for section in (f,f.get('side')):
        if not section:continue
        x,y,d=np.array(section['points'],dtype=int).T
        assert (x%3==0).all() and (y%3==0).all() and (x>=0).all() and (y>=0).all()
        assert np.array_equal(q[y//3,x//3],d) and min(d)>0
    json.dumps(f,allow_nan=False)
def run(parallel):
    solver=bt.Tracker(parallel=parallel)
    trace=[]
    seq=9000
    tick=(1<<54)-1750200
    times=[];matched=[];err=[]
    def once(args,epoch=89,gap=1,clocks=None,require=None):
        nonlocal seq,tick
        tick=(tick+(gap*900000 if clocks is None else clocks))&((1<<64)-1)
        seq=(seq+gap)&0xffffffff
        q,pair,truth=render(**args,seed=seq)
        t0=time.perf_counter()
        f=solver.predict(q,*pair,epoch,str(tick),seq)
        ms=(time.perf_counter()-t0)*1000.
        check_q6(f,q)
        if require is not None:
            assert solver.route==require,(solver.route,require,args)
        if args.get('empty'):
            assert f is None and solver.previous is None
        if args.get('front_only') or args.get('empty'):
            assert not closed(f)
        if closed(f):
            sizes=np.sort([*f['lengths'],f['side']['distance']])
            dims=np.sort(truth['sz'])
            err.append(float(np.max(abs(sizes/dims-1.))*100.))
            assert err[-1]<7.,(err[-1],f['lengths'],seq)
        trace.append(solver.route)
        if solver.route=='tracked':matched.append(ms)
        times.append(ms)
        return f
    try:
        for i in range(22):
            arg=dict(center=(i*.007,0.,16.5),roll=2+i*.06)
            assert closed(once(arg)),(i,arg)
        assert trace.count('tracked')>=16 and trace[0]=='search'
        assert 'tracked '*8 not in (' '.join(trace)+' ')
        assert closed(once(dict(center=(1.,.5,12.5)),require='search'))
        once(dict(front_only=True,center=(1.,.5,12.5)))
        once(dict(empty=True),require='search')
        assert closed(once({},require='search'))
        once({},epoch=90,require='search')
        once({},epoch=90,clocks=0,require='search')
        once({},epoch=90,gap=0,clocks=900000,require='search')
        once({},epoch=90,gap=12,require='search')
        once({},epoch=90,clocks=7500000,require='search')
        # Frame counter and clock wraps are valid unsigned deltas.
        seq=(1<<32)-2;tick=(1<<64)-1200000
        assert closed(once({},require='search'))
        assert closed(once({},require='tracked'))
        assert tick<900000 and seq==0
        q,eyes,_=render()
        for bad in [q[:100],q.astype('u1')]:
            try:solver.predict(bad,*eyes,89,57,23)
            except ValueError:pass
            else:raise AssertionError('shape/type')
            assert solver.key is None
        q.fill(65535)
        assert solver.predict(q,*eyes,89,57,23) is None
        assert solver.previous is None
        print('PASS temporal',len(trace),'parallel',parallel,'tracked',len(matched),
              'max error %',round(max(err),2),'all ms',np.percentile(times,[50,95]).round(2),
              'tracked ms',np.percentile(matched,[50,95]).round(2),flush=True)
    finally:
        solver.close()
    return trace,err

if __name__=='__main__':
    bf.native.attach()
    a=run(False)
    b=run(True)
    assert a==b
    print('PASS sequential/parallel decisions and dimensions identical')
