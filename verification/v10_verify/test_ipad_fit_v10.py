"""Analytical projection test only. No file reads from the capture tree."""
from ipad_fit_v10 import (board,solve,cp,SIZE,eligible,checks,cv2,np,describe)
def scene(pitch=18.3):
    rng=np.random.default_rng(76523)
    K1=np.array([[581.,0.,315.],[0.,583.,244.],[0.,0.,1.]])
    K2=np.array([[592.,0.,321.],[0.,590.,239.],[0.,0.,1.]])
    plane=board(pitch).astype(float)
    plane-=np.mean(plane,axis=0)
    d1=np.array([-.184,.027,.0005,-.001,0.])
    d2=np.array([-.193,.051,-.0008,.0006,0.])
    A=cv2.Rodrigues(np.array([.003,-.013,.006]))[0]
    T=np.array([-30.353,.15,.04])
    views=[]
    for i in range(32):
        shift=np.array([(i%3-1)*75.,((i//3)%3-1)*59.,rng.uniform(377,543)])
        M=cv2.Rodrigues(rng.uniform(-.54,.54,3))[0]
        xyz=plane@M.T+shift
        def eye(P,K,D):
            uv,_=cv2.projectPoints(P,np.zeros(3),np.zeros(3),K,D)
            return (uv+rng.normal(0.,.046,uv.shape)).astype("f")
        views.append((i+1,eye(xyz,K1,d1),eye(xyz@A.T+T,K2,d2)))
    return views,float(np.linalg.norm(T))
def test():
    views,trueB=scene()
    tr=[p for p in views if p[0]%5]
    test=views[4::5]
    assert eligible(tr) and not eligible(tr[:3]) and not eligible(tr[:1]*27)
    out=solve(tr,18.3)
    checks0=checks(out,test)
    assert not set(out['fit_ids'])&{p[0] for p in test}
    assert abs(out['baseline_mm']-trueB)<.09 and out['rms']<.11 and checks0['rect_y_px']['p95']<.22
    out.update(valid=True,heldout=len(test),p95_vertical_px=checks0['rect_y_px']['p95'])
    g,metadata,c=cp.build(out,epoch=90,buf_rows=256)
    wrong=[(i,L,R+[0.,3.]) for i,L,R in test]
    assert checks(out,wrong)['rect_y_px']['p95']>1.
    print("SYNTHETIC PASS",len(tr),len(test),"invalid validation rejected","grid",g.shape,metadata["min_buffer_rows"])
if __name__=="__main__":test()
