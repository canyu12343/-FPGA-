"""Independent optical fixtures. No cv2, tracker, camera, or measured labels."""
import numpy as np


def cases():
    rigs = [(640,480,585.,589.,318.,237.,-.17,900.,300.),
            (1280,720,1120.,1126.,636.,362.,.23,1500.,500.)]
    bits = ((np.arange(8)[:,None] & (1,2,4)) != 0).astype(float)-.5
    for w,h,fx,fy,cx,cy,offset,base,dz in rigs:
        cam = dict(width=w,height=h,fx=fx,fy=fy,cx=cx,cy=cy,d_cx=offset,baseline_mm=30.4)
        for k in range(4):
            for width in (128.,210.,290.):
                for angle in (22.,29.,36.,47.,55.,64.,71.):
                    s = -1 if (int(angle)+k)%2 else 1
                    a,t,r = np.deg2rad([s*angle,(7.,19.)[k%2],s*4.])
                    vertical = [0.,-np.cos(t),-np.sin(t)]
                    horizon = np.array([[1.,0.,0.],[0.,-np.sin(t),np.cos(t)]])
                    yaw = np.array([[np.cos(a),np.sin(a)],[-np.sin(a),np.cos(a)]])
                    roll = np.array([[np.cos(r),np.sin(r),0.],[-np.sin(r),np.cos(r),0.],[0.,0.,1.]])
                    axes = np.vstack([vertical,yaw@horizon])@roll
                    origin = [s*60.+15.2,26.,base+dz*k]
                    yield cam,origin+(bits*(216.,420.,width))@axes


def step(points,cam,angle):
    center = points.mean(axis=0)
    r = points-center
    u = points[1]-points[0]
    u = u/np.linalg.norm(u)
    a = np.deg2rad(angle)
    return center+r*np.cos(a)+np.cross(u,r)*np.sin(a)+((r@u)[:,None]*u)*(1.-np.cos(a))
