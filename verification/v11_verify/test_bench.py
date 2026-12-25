"""Validate pose equivalence and independent Q6 ray support. No camera."""
from test_turn import rejects,np,m
from geometry_v11 import fixed_session as bench, capture_scope

cam=dict(fx=600.,fy=600.,cx=320.,cy=240.,baseline_mm=30.,d_cx=0.)

def shape(angle=0.,a=160.,b=72.,z=700.):
    c,s=np.cos(np.radians(angle)),np.sin(np.radians(angle))
    spans=np.array([[0.,-100.,0.],[a*c,0.,a*s],[-b*s,0.,b*c]])
    bits=np.column_stack([(np.arange(8)&k)>0 for k in (1,2,4)]).astype(float)
    pts=(bits-.5)@spans+[15.,0.,z]
    return m.geometry([a,b,100.],pts,cam)

def cases():
    old=dict(epoch=93,cal=57,id=(1<<32)-4,tick=str((1<<64)-3500000),crc=167)
    current=dict(old,id=4,tick="3700000",crc=811)
    capture_scope.validate(old,current,2,2)
    rejects(lambda:capture_scope.validate(old,current,2,3),"different_profile")
    rejects(lambda:capture_scope.validate(old,dict(current,id=3),2,2),"duplicate_view")
    rejects(lambda:capture_scope.validate(old,dict(current,tick="450"),2,2),"discontinuity")
    rejects(lambda:capture_scope.validate(old,dict(current,crc=167),2,2),"duplicate_view")
    rejects(lambda:capture_scope.validate(current,old,2,2),"discontinuity")
    x=shape()
    for a,b,theta,diff in ((160,72,0,0),(160,72,90,90),(72,160,90,0),
                           (160,72,180,0),(160,72,150,30),(160,72,-75,75)):
        y=shape(theta,a,b)
        assert abs(bench.view_difference(x,y)-diff)<.0001
    assert bench.view_difference(shape(0,88,88),shape(90,88,88))<.0001
    assert bench.view_difference(shape(0,88,88),shape(45,88,88))>44.99
    q=np.full((480,640),round(64*18000/(700.-36.)),np.uint16)
    c=np.full(q.shape,130,np.uint8)
    data=(None,None,q,c)
    good=dict(box=x,converged=True)
    r=bench.verify_box(good,data,cam)
    assert r["trusted"]==r["agree"] and r["cells"]==9
    rejects(lambda:bench.verify_box(dict(good,converged=False),data,cam),"did_not_converge")
    rejects(lambda:bench.verify_pair(good,good,None,data,data,cam),"angle_difference")
    rejects(lambda:bench.verify_box(dict(good,box=shape(z=820)),data,cam),"depth_conflict")
    c[:]=0
    rejects(lambda:bench.verify_box(good,data,cam),"unconfirmed_planes")
    c[234:250,334:348]=130
    rejects(lambda:bench.verify_box(good,data,cam),"depth_conflict")
    print("PASS 90 degree rotation, axis exchange, repeated and square poses, plane vetoes")
if __name__=="__main__":cases()
