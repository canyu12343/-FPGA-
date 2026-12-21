"""Exhaustive VGA per-pixel checks on generated data. No camera and no label."""
from live_binding import current,mi,require,np,WORK,stamp,sha,Path,time,store
from geometry_v11 import grid_cache
import ctypes


def mapping(grid):
    v=np.frombuffer(grid,dtype="<i2").reshape(31,41,2,2).astype(np.int64)
    y,x=np.mgrid[0:480,0:640]
    a=x[...,None,None]%16
    b=y[...,None,None]%16
    out=np.full((480,640,2,2),128,"i8")
    for j in range(2):
        for i in range(2):
            out+=v[(y>>4)+j,(x>>4)+i]*(a if i else 16-a)*(b if j else 16-b)
    u,w=(out//256).transpose(3,0,1,2)
    valid=(u>=0)&(w>=0)&(u<639*16)&(w<479*16)
    # The plan is checked independently, not used for rendering.
    plan=np.where(valid,((w//16*640+u//16)*256+(w%16)*16+u%16),0xffffffff)
    return plan.reshape(-1),u,w,valid


def paint(grid,seed):
    plan,u,v,valid=mapping(grid)
    data=seed.integers(0,256,(480,640,7),dtype="u1")
    x=np.where(valid,u//16,0)
    y=np.where(valid,v//16,0)
    grey=np.full((480,640,2),128,"i8")
    for j in range(2):
        for i in range(2):
            raw=data[y+j,x+i,[0,1]]
            grey+=raw*(u%16 if i else 16-u%16)*(v%16 if j else 16-v%16)
    data[...,2:4]=np.where(valid,grey//256,0)
    return plan,data


def run():
    _,_,active=current()
    rng=np.random.default_rng(744011)
    lib=mi.metric_lib()
    q=[]
    y,x=np.mgrid[:31,:41]
    base=np.stack([256*x,256*y]*2,axis=-1)
    for j in range(16):
        if j==0:grid=active
        elif j==1:grid=np.array(base,dtype="<i2").tobytes()
        elif j<8:
            grid=np.array(base+rng.integers(-537,538,base.shape),dtype="<i2").tobytes()
        elif j<12:grid=rng.integers(-32768,32768,base.shape,dtype="<i2").tobytes()
        else:grid=np.full_like(base,(-32768,32767,0,-1)[j-12],dtype="<i2").tobytes()
        checker=grid_cache.Plan(grid)
        ref,data=paint(grid,rng)
        require(np.array_equal(checker.plan,ref) and not checker.plan.flags.writeable,"wrong grid")
        lut=np.frombuffer(grid,dtype="<i2")
        def v10(b):return lib.verify_metric_pair(b,len(b),lut.ctypes.data,lut.size)
        for step in range(5):
            if step:
                # Flip one output code, then many, leaving input planes unchanged.
                info=data[:,:,2:4]
                if step==1:info[11,57,1]^=1
                elif step==2:info[0,0,0]^=255
                elif step==3:info[::2,1::3]^=43
                else:data[:,:,0]^=127
            b=data.tobytes()
            errors=v10(b)
            require(checker.check(b)==errors and (errors==(0,1,2)[step] if step<3 else errors>0),
                      "inspection mismatch")
        if j==0:
            for i in range(144):
                row=[None,None]
                for k in (i%2,1-i%2):
                    t=time.perf_counter()
                    e=(v10,checker.check)[k](b)
                    row[k]=(time.perf_counter()-t)*1e3
                    require(e==errors,"unstable")
                if i>=4:q.append(row)
    for bad in (b[:5],bytearray(b),b+b):
        try:checker.check(bad)
        except ValueError:pass
        else:raise AssertionError("wrong byte layout")
    out=WORK/("grid_check_"+stamp()+".json")
    a=dict(versions={p.name:sha(p) for p in (Path(__file__),Path(grid_cache.__file__),
            grid_cache.SOURCE,grid_cache.MODULE,mi.CPP,mi.DLL)},grids=16,pairs=80,usages=len(q),
            ms=np.percentile(q,[50,95,100],axis=0).round(5).tolist())
    print("PASS all map addresses, paired pixel verification, corruption and ABI",a["ms"],out.name,store(out,a))


if __name__=="__main__":run()
