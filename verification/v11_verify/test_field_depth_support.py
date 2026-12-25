"""Synthetic coverage classes and disagreement at a depth edge."""
import numpy as np
from field_depth_support import window,SHAPE,require
from udp_contest_v9 import DTYPE


def test():
    frames=np.zeros((8,*SHAPE),dtype=DTYPE)
    valid=0xc2
    def hit(j,y,x,d=512,c=valid):
        frames["disp_q"][j,y,x]=d
        frames["conf"][j,y,x]=c
    hit(0,0,1)
    hit(7,0,2)
    for j in [0,1,4]:hit(j,0,3)
    for j in [0,1,7]:hit(j,0,4)
    # Three close observations confined to one half do not qualify.
    for j in [4,5,7]:hit(j,0,5)
    for j in [1,4,7]:hit(j,0,6,512,0x42)
    for j in [2,3,6]:hit(j,0,7,512,0x02)
    for j in range(8):
        hit(j,0,8,0)
        hit(j,0,9,6144)
        hit(j,0,10,600,0xd2)
    for k in (11,12):
        for j,d in zip([0,4,7],[512,536,560+(k-11)]):hit(j,0,k,d)
    # Cell A has one invalid return. Cell B has four returns from two layers.
    for y,x in ((2,0),(3,0),(2,1)):hit(7,y,x)
    for y in [2,3]:
        hit(7,y,2)
        hit(7,y,3,640)
    q,c=frames["disp_q"].copy(),frames["conf"].copy()
    masks,diff,states=window(frames)
    require(states[0,:13].tolist()==[0,1,2,3,4,2,2,0,0,0,0,4,2],"coverage roles")
    require(masks["recovered"].sum()==1 and masks["stable"].sum()==3,"halves")
    require(masks["painted_without_return"][3,1] and
            masks["last_not_painted"][2:4,2:4].all(),"boundary classification")
    require(diff[0,11]==.75 and diff[0,12]==49/64,"paired delta")
    require(np.array_equal(q,frames["disp_q"]) and np.array_equal(c,frames["conf"]),"mutation")
    print("PASS 5 support classes, validity, both halves, 24-code boundary, 2x2 masks, immutable Q6")


if __name__=="__main__":
    test()
