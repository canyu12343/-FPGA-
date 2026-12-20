"""Windowed height proof. Table warp and support ring are computed once per candidate."""
from surface_ops_v9 import np,cv2,motion,phase
from udp_contest_v9 import reliable
from contest_locator_v9 import mad
from surface_select_v9 import coherence,alternative
from surface_realtime_v9 import null_ok,separated,supported,FAIL


class Patch:
    def __init__(self,q,c,pair,coeff,p,sigma,box,path=None):
        x0,y0,x1,y1=map(int,box)
        h,w=q.shape
        fx,fy,cx,cy,B,dc=coeff
        if not (0<=x0<x1<w and 0<=y0<y1<h):raise ValueError("invalid_extent")
        a,b=max(0,x0-40),max(0,y0-40)
        sl=np.s_[b:min(h,y1+41),a:min(w,x1+41)]
        y,x=np.ogrid[sl]
        table=(x.astype("f")-cx)/fx*np.float32(p[0])+(y.astype("f")-cy)/fy*np.float32(p[1])+np.float32(p[2])
        xr=x.astype("f")-table-np.float32(dc)
        overlap=(xr>=4)&(xr<w-5)&(table>fx*B/9000)&(y>=3)&(y<h-3)
        if path is None:mask=((x>=x0)&(x<=x1)&(y>=y0)&(y<=y1)).astype("u1")
        else:
            mask=np.zeros(table.shape,"u1")
            cv2.fillPoly(mask,[np.rint(path-[a,b]).astype("i")],1)
        disp=q[sl].astype("f")/64.-np.float32(dc)
        valid=reliable(q[sl],c[sl])&overlap
        residual=disp-table
        near=cv2.dilate(mask,np.ones((25,25),"u1"))==0
        ring=(cv2.dilate(mask,np.ones((67,67),"u1"))>0)&near
        reference=valid&(abs(residual)<=max(4.*sigma,.12))
        desk=reference&ring
        sites=valid&(mask>0)&(disp>fx*B/4500.)&(disp<fx*B/135)
        high=sites&(residual>2.5*sigma)
        if desk.sum()<100 or high.sum()<12 or sites.sum()<30:raise ValueError("no_local_desk")
        self.mask=mask
        self.coeff=coeff
        self.a=a;self.b=b;self.pair=pair;self.sl=sl;self.p=p;self.sigma=sigma
        self.valid=valid;self.delta=residual;self.desk=desk;self.ref=reference
        self.xr=xr;self.y=y;self.overlap=overlap
        # Same displacement statistics on native pixels even for decimated proposals.
        ref=mad(residual[desk])
        offset=float(np.median(residual[desk]))
        sep=float(np.median(residual[sites]))-offset
        rise=float(np.median(residual[high]))-offset
        self.evidence=dict(rise=rise,sep=sep,sigma=max(sigma,ref),offset=offset,sites=int(sites.sum()),
                           support=int(desk.sum()),elevated=int(high.sum()),fraction=float(desk.sum()/max(1,ring.sum())))

    def shift(self):
        a,b=self.a,self.b
        left=self.pair[0][self.sl].astype("f")
        # Only horizontal coordinates move. Restrict type conversion to this scanline band.
        right=cv2.remap(self.pair[1][self.sl[0]].astype("f"),self.xr,
                        np.broadcast_to((self.y-b).astype("f"),self.xr.shape),cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
        def blurred(s):return [cv2.GaussianBlur(im,(0,0),s) for im in (left,right)]
        sm=max(.9,min(.42*self.evidence["rise"],4.))
        fine=blurred(.9)
        base=motion(*fine,self.desk)
        shell=cv2.dilate(self.mask,np.ones((9,9),"u1"))>0
        body=motion(*(fine if sm==.9 else blurred(sm)),shell&self.overlap,sm)
        margin=body["dx"]-base["dx"]
        se=float(np.hypot(body["error"],base["error"]))
        return dict(self.evidence,body=body,outer=base,effect_px=margin,se_px=se,blur=sm)

    def register(self):
        mask=self.mask
        # This has the same radius as the fine optical pass in plane_delta_v9.
        interior=cv2.erode(mask,np.ones((5,5),"u1"))>0
        edge=cv2.dilate(mask,np.ones((3,3),"u1"))>0
        ring=(cv2.dilate(mask,np.ones((23,23),"u1"))==0)&self.ref
        x,y,w,h=cv2.boundingRect(mask)
        ring[:max(0,y-30)]=False
        ring[y+h+30:]=False
        ring[:,:max(0,x-30)]=False
        ring[:,x+w+30:]=False
        if ring.sum()<200:raise ValueError("no_lateral_support")
        def displacement(inside):
            yy,xx=np.nonzero(inside)
            return phase(self.pair,self.coeff,self.p,yy+self.b,xx+self.a)
        core=interior&self.valid
        if core.sum()<35:raise ValueError("little_measured_elevation")
        outer=displacement(ring)
        body=displacement(edge)
        d=self.delta[core]
        result=dict(whole=body,ring=outer,delta=body["dx"]-outer["dx"],sd=float(np.hypot(body["sigma"],outer["sigma"])),
                    central=float(np.median(d)-np.median(self.delta[ring])),spread=max(self.sigma,mad(d)),
                    raw_count=len(d),sigma=self.sigma)
        try:
            inside=displacement(interior)
            result.update(inside=inside,inner=inside["dx"]-outer["dx"],se=float(np.hypot(inside["sigma"],outer["sigma"])))
        except FAIL:pass
        return result


def check_component(q,c,pair,cam,coeff,p,sigma,first):
    box=first["box"]
    x,y,X,Y=box
    dense=first["points"]*4>.60*(X-x+1)*(Y-y+1)
    match=None
    if dense:
        # Coherent Q6 matching removes much more contrast than the desk for close parcels.
        z=first["xyz_mm"][2]
        if coeff[0]*coeff[4]/z-(np.dot(first["xyz_mm"],p)/z)>1.:
            try:
                match=coherence(pair,q,c,cam,p,sigma,box)
                if alternative(match) and match["avg"]>3.:
                    return dict(first,evidence="q6_aligned",match=match)
            except FAIL:pass
    try:
        patch=Patch(q,c,pair,coeff,p,sigma,box)
        stats=patch.shift()
        if null_ok(stats):return dict(first,evidence="q6_component",optical=stats)
        if match is None:match=coherence(pair,q,c,cam,p,sigma,box)
        if alternative(match):return dict(first,evidence="q6_aligned",match=match)
        if stats["effect_px"]>0 and stats["rise"]<1.:
            d=patch.register()
            if supported(d):return dict(first,evidence="phase_component",phase=d)
    except FAIL:pass

