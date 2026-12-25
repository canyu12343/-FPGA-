"""Projection, coverage, stable cell index and split checks on analytic planes."""
from dev_pixels import np,cv2,require
from geometry_v11.quality import lattice_floor as fit
from geometry_v11.optics import native
from bench_room import CAM
from test_scoped_motion import expect,packet


def floor(height,angle,roll):
    a,r=np.deg2rad([angle,roll])
    down=np.array([-np.sin(r)*np.cos(a),np.cos(r)*np.cos(a),np.sin(a)])
    v,u=np.mgrid[:480,:640]
    expected=CAM["fx"]*CAM["baseline_mm"]/height*down
    q=expected[0]*(u-CAM["cx"])/CAM["fx"]+expected[1]*(v-CAM["cy"])/CAM["fy"]+expected[2]
    ok=(q>3.)&(q<95.)
    return np.where(ok,np.rint(q*64.),0).astype("u2"),down


def checked(q):
    f=packet()
    f["disp_q"]=q
    f.flags.writeable=False
    return native.Evidence(f)


def run():
    cv2.setNumThreads(1)
    count=0
    for height in (160.,353.,490.):
        for pitch in (8.,20.,35.):
            q,down=floor(height,pitch,-2.5)
            q[15:158,80:530]=7*64
            q[170:320,185:415]=41*64
            ev=checked(q)
            _,p=fit.fit(ev,CAM,0.)
            err=float(np.degrees(np.arccos(np.clip(-down@p["normal"],-1,1))))
            require(abs(p["height_mm"]-height)<.4 and err<.05,"ground precision")
            before=fit.votes(ev,0,CAM)
            ev.pool[0,:96,:144]=0
            after=fit.votes(ev,0,CAM)
            common,i1,i2=np.intersect1d(before.cell,after.cell,return_indices=True)
            require(len(before.cell)>len(common)==len(after.cell) and
                    np.array_equal(before.pixel[i1],after.pixel[i2]),"remote vote changed")
            def triple(s):
                ids=s.cell[s.triples(np.ones(len(s.d),bool))].astype(np.int64)
                return (ids[:,0]*fit.TOTAL+ids[:,1])*fit.TOTAL+ids[:,2]
            require(np.isin(triple(after),triple(before)).all(),"new proposals on deletion")
            count+=1
    # No floor, no bottom support or the two halves describe different tables.
    f=checked(np.full((480,640),28*64,"u2"))
    expect("no_ground_direction",fit.fit,f,CAM,.1)
    q,_=floor(310.,15.,0.)
    q[228:]=0
    expect("no_lower_span",fit.fit,checked(q),CAM,.1)
    a,_=floor(340.,15.,0.)
    b,_=floor(410.,15.,0.)
    f=checked(np.stack([a]*4+[b]*4))
    # Upper median supports the nearer table. When the last half sees the
    # farther table, the seed already contradicts that consensus.
    expect("floor_ill_conditioned",fit.fit,f,CAM,.1)
    f=checked(np.stack([b]*4+[a]*4))
    expect("inconsistent_floor",fit.fit,f,CAM,.1)
    expect("moved_surface",fit.fit,f,CAM,1.001)
    print("PASS fixed-cell samples and stable triple ids",count,"rooms plus no plane, crop, split, motion")


if __name__=="__main__":run()
