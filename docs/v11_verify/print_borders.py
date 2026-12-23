"""Inspect optical line offsets on the generated print test. Offline metrics only."""
import argparse
import test_print_extent as dataset
from dev_pixels import cv2,np
from geometry_v11 import measure,panels as p
from geometry_v11.field_lab import panel
from geometry_v11.studio import chart_envelope as edges,chart_search as search


def show(i,case):
    cam=dataset.contact.CAM
    s,data,wire,seed=dataset.fixture(i,case)
    patch=search.nominate(data,cam,seed)
    rotation=search.axes(data,cam,patch)
    xy=patch.xy@rotation
    lo,hi=np.percentile(xy,[.5,99.5],axis=0)
    point=(s["ctr"]-patch.center)@patch.basis@rotation/patch.scale
    size=s["wh"]/patch.scale
    truth=np.ravel(np.column_stack([point-.5*size,point+.5*size]))
    print("case",i,case,"sizes",size.round(1))
    for name,source in [("near",False),("wide",True)]:
        err=[]
        for k,(a,b) in enumerate(((0,-1),(0,1),(1,-1),(1,1))):
            try:
                offset=(edges.signal(data,cam,patch,rotation,lo,hi,a,b) if source else
                        panel.scan(data,cam,patch,rotation,lo,hi,a,b,18.)[0])
                err.append(round(float((offset-truth[k])*b),2))
            except measure.NUMERIC as e:err.append(str(e))
        print(name,err)


if __name__=="__main__":
    cv2.setNumThreads(1)
    for i in [0,1,2,3,4,5,7]:
        show(i,"bars")
        show(i,"bands")
