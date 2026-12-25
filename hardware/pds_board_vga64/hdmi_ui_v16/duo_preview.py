"""Pure synthetic stereo test card, reference RGB565 expansion and display checks."""
import numpy as np
from duo_art import Duo,LEFT,RIGHT
from panel_art import ROOT,colors,numbers,DIGIT,BASE
from panel_preview import make_scene,save_raster


def synthetic():
    # Two distinct input memories derived from a test card. Not calibration data.
    raw,_,_=make_scene()
    y,x=np.mgrid[:240,:320]
    v=(raw&15)*17
    # Intersect the camera rays with the tilted test carton, in metres.
    m,n=(x+.5-160)/310.,(y+.5-120)/310.
    c,s=np.cos(np.deg2rad(16)),np.sin(np.deg2rad(16))
    dy,dz=n*c+s,c-n*s
    a,b=np.cos(np.deg2rad(28)),np.sin(np.deg2rad(28))
    near,far=0.,4.
    for start,delta,left,right in [(-a*.039+b*.752,a*m-b*dz,-.17,.17),
            (-b*.039-a*.752,b*m+a*dz,-.096,.096),(0,dy,.105,.345)]:
        u,w=(left-start)/delta,(right-start)/delta
        near,far=np.maximum(near,np.minimum(u,w)),np.minimum(far,np.maximum(u,w))
    obj=near<far
    tint=obj & (v>=65) & (v<232)
    channels=[]
    for k,scale in enumerate((1.20,.95,.68)):
        ch=v*np.where(tint,scale,(.88,.98,1.08)[k])
        channels.append(np.clip(np.rint(ch),0,255).astype(np.uint16))
    r,g,b=channels
    p=((r>>3)<<11)|((g>>2)<<5)|(b>>3)
    right=p[y,np.where(x+13<320,x+13,625-x)]
    return p,right


def expand(p):
    p=p.astype(np.uint32)
    r,g,b=p>>11,(p>>5)&63,p&31
    r,g,b=(r<<3)|(r>>2),(g<<2)|(g>>4),(b<<3)|(b>>2)
    return (r<<16)|(g<<8)|b,(r+2*g+b)>>2


def overlay(images,fps=(30,30),live=(True,True),muted=False):
    design=Duo()
    design.tiles()
    p=design.image
    p[p==DIGIT]=0
    p[p==LEFT]=4 if live[0] else 11
    p[p==RIGHT]=5 if live[1] else 11
    glyphs=numbers()
    def digits(x,y,s,base):
        for i,char in enumerate(s):
            g=glyphs["0123456789+- ".index(char)]
            p[y:y+32,x+i*16:x+(i+1)*16]=base+g
    views=[]
    for i,frame in enumerate(images):
        video,lum=expand(frame)
        views.append((video,lum))
        digits(i*640+512,76,"%2d"%fps[i] if live[i] and fps[i] is not None else "--",112+16*i)
        digits(i*640+32,656,"%3d"%int(lum.mean()) if live[i] else " - ",32+64*i)
    result=np.array(colors()+[0]*(256-len(colors())),np.uint32)[p]
    y,x=np.mgrid[:480,:640]
    u,v=np.minimum(x,639-x),np.minimum(y,479-y)
    corners=((u>=16)&(v>=16)&(u<38)&(v<38)&((u<18)|(v<18)))
    for i,(video,lum) in enumerate(views):
        view=result[120:600,i*640:(i+1)*640]
        view[:]=np.repeat(np.repeat(video,2,axis=0),2,axis=1) if live[i] else 0x081824
        if live[i]:view[corners]=BASE[4+i]
        sums=lum.reshape(240,40,8).sum(axis=(0,2)).tolist()
        for j,total in enumerate(sums):
            col=i*640+209+j*10
            height=1+(total>>14)+(total>>15)+(total>>16) if live[i] else 0
            result[644:697,col:col+7]=0x152b3b
            result[697-height:697,col:col+7]=BASE[4+i]
    result[120:600,638:642]=BASE[3]
    return result & (0xf0f0f0 if muted else 0xffffff)


if __name__=="__main__":
    target=ROOT/".sim_out/v11/display_ui"
    target.mkdir(exist_ok=True,parents=True)
    save_raster(target/"duo_synthetic.png",overlay(synthetic()))
    print("Saved synthetic 1280 x 720 test raster")
