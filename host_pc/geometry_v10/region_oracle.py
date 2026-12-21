"""Independent masked SAUF computation of diagnostic topology from hardware Q6.

No color, calibration or depth estimation. Check the wire contract, including
the sorted raw records. Never retain points, the label map or an image.
"""
import numpy as np
import cv2
import zlib

def topology(q):
    if q.ndim!=2 or q.dtype!=np.uint16 or not (0<q.size<=921600):
        raise ValueError("unexpected raster")
    fg=((q>=64)&(q<=6080)).astype("u1")
    n,idx,s,c=cv2.connectedComponentsWithStatsWithAlgorithm(fg,4,cv2.CV_32S,cv2.CCL_WU)
    candidates=np.flatnonzero(s[1:,4]>=16)+1
    # SAUF label order is row-major. Use a stable area sort for ties.
    ordered=candidates[np.argsort(-s[candidates,4],kind="stable")[:4]]
    sums=np.bincount(idx.ravel(),weights=q.ravel(),minlength=n)
    packed=0
    for rank,j in enumerate(ordered):
        x,y,w,h,size=map(int,s[j])
        first=int(np.flatnonzero(idx[y]==j)[0])
        # Centroids are double. Rounding back to integer coordinates is exact
        # for these bounds and is checked against integer masks in regression.
        sx,sy=(int(round(t*size)) for t in c[j])
        data=(first,x,y,x+w-1,y+h-1,size,sx,sy,int(sums[j]))
        word=0
        for value,bits in zip(data,(12,12,12,12,12,20,32,32,36)):
            if not 0<=value<1<<bits:
                raise ValueError("overflow")
            word=(word<<bits)|value
        packed|=word<<(rank*180)
    return dict(fg=int(q.size-s[0,4]),components=n-1,largest=int(s[ordered[0],4]) if len(ordered) else 0,
                crc=zlib.crc32(packed.to_bytes(90,"little")),hits=(1<<len(ordered))-1)
