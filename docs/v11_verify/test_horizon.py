"""Analytic projective checks with known physical corners, no real or holdout input."""
import numpy as np
from dev_pixels import require
from geometry_v11 import field_corner as fc,measure,panels
from geometry_v11.joint import lines
from geometry_v11.quality import horizon_fit as hf


def run():
    cam=dict(fx=623.,fy=626.,cx=323.,cy=234.,baseline_mm=30.5,d_cx=.5)
    total=0
    rng=np.random.default_rng(741529)
    while total<480:
        tilt=rng.uniform(-.03,.40)
        roll=rng.uniform(-.04,.04)
        n=np.array([np.cos(tilt)*np.sin(roll),-np.cos(tilt)*np.cos(roll),-np.sin(tilt)])
        c=fc.Chart((n,rng.uniform(155.,462.)),cam)
        peak=rng.uniform(5.7,36.)
        phi=rng.uniform(.37,1.24)
        length,width=rng.uniform(57.,440.,size=2)
        height=rng.uniform(66.,322.)
        middle=rng.uniform(-96.,96.)
        center=c.B*(middle*c.u+c.F*c.t)/peak-c.h*c.n
        a=length*(np.cos(phi)*c.t-np.sin(phi)*c.u)
        b=width*(np.sin(phi)*c.t+np.cos(phi)*c.u)
        v=center+lines.COEFFICIENTS@np.stack([height*n,a,b])
        uv=lines.projection(v,cam)[0]
        code=c.F*c.B/v[:,2]+cam["d_cx"]
        u,y,d=c.chart(uv,code)
        edges=u[[2,0,4]]
        intercept,cap=y[:2]
        shape=hf.vertices(c,np.r_[edges,intercept,cap,phi,peak])
        require(np.max(abs(shape-v))<1.e-7,"lift")
        alpha=np.linspace(0.,1.,31)[:,None]
        for i,j,back in ((2,0,False),(0,4,False),(2,6,True),(6,4,True)):
            p=v[i]+alpha*(v[j]-v[i])
            px=panels.project(p,cam)
            depths=c.F*c.B/p[:,2]+cam["d_cx"]
            x,_,depth=c.chart(px,depths)
            value=hf.factors(edges,np.array([phi]),c.F,x)[int(back)]
            require(np.max(abs(value*peak-depth))<1.e-7,"wrong rear derivative")
        total+=1
    print("PASS",total,"tilted rigs and",total*4*31,"independent side probes")


if __name__=="__main__":run()
