"""Independent VGA grid interpolation, differential native transport, no camera."""
from test_ipad_fit_v10 import scene,solve,checks,cp,np,SIZE
from geometry_v10 import metric_input_v10 as driver
from test_row_input import deliver,Receiver,wire,altered
import hashlib,zlib,sys,time
def synth(grid):
    r=np.zeros((480,640),dtype=wire.DTYPE)
    rng=np.random.default_rng(164252)
    for i,k in enumerate(['left','right']):
        raw=r["raw_"+k]
        raw[:]=rng.integers(0,256,SIZE[::-1],dtype='u1')
        u,v=cp.lut_grid_to_pixel_coords_q4(grid[:,:,2*i:2*i+2],*SIZE)
        valid=(u>=0)&(v>=0)&(u<639*16)&(v<479*16)
        x,y=u[valid]//16,v[valid]//16
        a,b=u[valid]%16,v[valid]%16
        p=(raw[y,x]*(16-a)*(16-b)+raw[y,x+1]*a*(16-b)+raw[y+1,x]*(16-a)*b+raw[y+1,x+1]*a*b)
        r[k][valid]=((p+128)//256).astype('u1')
    r["disp_q"]=1031
    r["conf"]=130
    return r.tobytes()
def packets(b,p):
    c=wire.CERT.pack(7745,42,1829,1830,700000,689000,0,0,1031,0,0,0xcfff,0,0,0,0,0,0,0,900000)
    crc=zlib.crc32(b)
    return [wire.HEAD.pack(b"OSC9",931,k,1600,640,480,p.calib_id,p.epoch,0,crc if k==1599 else 0,
                p.flags+int(k==1599),6,7,2)+(c if k==1599 else wire.ZERO)+b[k*1344:(k+1)*1344] for k in range(1600)]

def run():
    # A fresh checkout has neither the V9 receive ring nor the span reader.
    # Build through the same checked entry points used by the workstation.
    import contest_native_v9
    from geometry_v10 import input_v10
    contest_native_v9.build()
    input_v10.build()
    driver.build()
    views,B=scene()
    v=solve([p for p in views if p[0]%5],18.3)
    v.update(valid=True,heldout=6,p95_vertical_px=checks(v,views[4::5])['rect_y_px']['p95'])
    grid,meta,c=cp.build(v,epoch=90,buf_rows=64)
    blob=grid.tobytes()
    key=hashlib.sha256(blob).hexdigest()
    b=synth(grid)
    p=wire.Profile(epoch=90,calib_id=c['calib_id'])
    dec=driver.MetricDecoder(p,blob,key)
    t=time.perf_counter()
    for _ in range(12):assert dec.rows(b)==0
    dur=(time.perf_counter()-t)/12*1000
    y,x=np.mgrid[:31,:41]
    identity=np.stack((x*256,y*256,x*256,y*256-14),2).astype('<i2').tobytes()
    for profile,data,tag in [(wire.Profile(epoch=89),blob,key),(wire.Profile(epoch=90),blob,key),
                    (p,identity,hashlib.sha256(identity).hexdigest()),(p,blob,"0"*64),(p,blob[:-4],key)]:
        try:driver.MetricDecoder(profile,data,tag)
        except ValueError:pass
        else:raise AssertionError("unverified calibration")
    total=0
    for i in range(9):
        profile=wire.Profile(epoch=90,calib_id=c['calib_id'],swap=i==1)
        rx=driver.MetricInput(profile,blob,key)
        ref=Receiver(profile)
        frame=packets(b,profile)
        if i==2:frame=packets(b,wire.Profile(epoch=90,calib_id=c['calib_id']^65536))
        if i==3:frame=packets(b,wire.Profile(epoch=91,calib_id=c['calib_id']))
        if i==4:frame[118]=altered(frame[118],17)
        if i==5:frame[65]=altered(frame[65],1201)
        if i==6:frame.pop(832)
        if i==7:frame[111],frame[112]=frame[112],frame[111]
        if i==8:frame[-1]=altered(frame[-1],29)
        deliver(rx,frame,ref)
        assert rx.dec.validated==int(i in (0,1,7)),i
        total+=len(frame)
    for eye in [2,3]:
        rx=driver.MetricInput(p,blob,key)
        wrong=altered(b,7*61530+eye)
        assert dec.rows(wrong)==1
        try:deliver(rx,packets(wrong,p))
        except ValueError as err:assert 'luma' in str(err)
        else:raise AssertionError('accepted corrupted remap')
        assert not rx.ring and not rx.receipts and rx.dec.counts['row_fault']==1
    print("SYNTHETIC PASS",total,"packets; 614400 samples per frame; both CRC-valid incorrect rasters rejected; verifier ms",round(dur,3))

if __name__=="__main__":run()

