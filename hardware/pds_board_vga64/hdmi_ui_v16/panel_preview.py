"""Reference raster and reproducible synthetic studio scene. No camera/file inputs."""
from pathlib import Path
import struct
import zlib
import numpy as np
from panel_art import Art, colors, numbers, rgb, HEAT, ROOT, glyph, ZONE, LIGHT, DIGIT


def make_scene():
    # Ray intersections with a cuboid on a tiled floor, in metres.
    v,u=np.mgrid[:240,:320]
    m,n=(u+.5-160)/310.,(v+.5-120)/310.
    t=np.deg2rad(16)
    c,s=np.cos(t),np.sin(t)
    rx,ry,rz=m,n*c+s,c-s*n
    rng=np.random.default_rng(48)
    noise=rng.normal(0,1,u.shape)
    floor=np.divide(.345,ry,out=np.full_like(ry,30.),where=ry>0)
    wall=1.87/rz
    d=np.minimum(floor,wall)
    x,z=d*rx,d*rz
    light=np.where(floor<wall,161.-27.*z+12.*x,84+20.*v/240)
    seam=(abs((x+.19)%.55-.275)<.002) | (abs((z+.09)%.53-.265)<.002)
    light-=np.where(floor<wall,seam*29.,(abs(x%.53-.265)<.004)*15.)
    light-=28.*np.exp(-((z-1.87)/.025)**2)*(floor<wall)
    light-=48.*np.exp(-((x+.03)/.205)**2-((z-.79)/.16)**2)
    # Object's footprint, and a soft cast shadow.
    roll=np.deg2rad(28)
    a,b=np.cos(roll),np.sin(roll)
    ox,oz=.039,.752
    shadow=(abs(a*(x-ox+.038)-b*(z-oz-.03))<.18) & (abs(b*(x-ox+.038)+a*(z-oz-.03))<.119)
    light-=36*shadow
    p1,p2=-a*ox+b*oz,-b*ox-a*oz
    r1,r2=a*rx-b*rz,b*rx+a*rz
    near=np.full_like(rx,.01)
    far=np.full_like(rx,4.)
    face=np.zeros_like(v)
    for j,(p,r,lo,hi) in enumerate([(p1,r1,-.17,.17),(p2,r2,-.096,.096),(0,ry,.105,.345)]):
        q0=(lo-p)/np.where(abs(r)<1.e-9,1.e-9,r)
        q1=(hi-p)/np.where(abs(r)<1.e-9,1.e-9,r)
        q=np.minimum(q0,q1)
        face[q>near]=j
        near=np.maximum(near,q)
        far=np.minimum(far,np.maximum(q0,q1))
    obj=(near<far) & (near<d)
    d[obj]=near[obj]
    w=(p1+d*r1+.17)/.34
    k=(p2+d*r2+.096)/.192
    h=(ry*d-.105)/.24
    wide,side,top=[obj&(face==j) for j in (1,0,2)]
    light[wide]=172.-22.*h[wide]
    light[side]=122.-21.*h[side]
    light[top]=206.+15.*k[top]
    light[wide&(abs(w-.5)<.065)]+=21
    light[top&(abs(w-.5)<.065)]+=19
    light[top&(abs(w-.5)<.005)]-=70
    light[side&(abs(k-.45)<.12)]+=17
    light[wide&((h<.016)|(h>.975)|(w<.012)|(w>.99))]-=47
    light[side&((h<.016)|(h>.975)|(k<.01)|(k>.98))]-=44
    # Printed packing label and handling marks.
    label=wide&(w>.1)&(w<.54)&(h>.23)&(h<.74)
    light[label]=238
    stripe=(np.floor(w*150).astype(int)*37%13)<6
    light[label&(w>.134)&(w<.5)&(h>.51)&(h<.68)&stripe]=26
    mark=glyph("PG200",28,True,True)
    i=((h-.295)/.145*mark.shape[0]).astype(int)
    j=((w-.145)/.34*mark.shape[1]).astype(int)
    hit=label&(i>=0)&(j>=0)&(i<mark.shape[0])&(j<mark.shape[1])
    light[hit]-=mark[i[hit],j[hit]]*.81
    for x0 in (.77,.86):
        light[wide&(((abs(w-x0)<.012)&(h>.63)&(h<.83))|
                    ((abs(w-x0)<.044-(.66-h)*.47)&(h>.56)&(h<.66)))]=30
    light[wide&(w>.707)&(w<.923)&(abs(h-.859)<.014)]=30
    light+=noise*3-19*(m*m+n*n)
    # Replicate view_cell's binned representation. The simulated disparity
    # has holes on purpose. A display must never interpolate a missing sample.
    q=np.clip(np.rint(64*(.0304*620/d+noise*.055)),1,6143).astype(int)
    idx=1+np.where(q<1024,q>>6,np.where(q<3072,12+(q>>8),18+(q>>9)))
    missing=(u<9)|(v<4)|(v>236)|(u>316)
    edge=np.maximum(abs(d-np.roll(d,1,axis=0)),abs(d-np.roll(d,-1,axis=1)))
    missing|=edge>.08
    missing|=np.roll(edge>.08,-1,axis=1)&~obj
    missing|=(noise>np.where(obj,2.74,2.38))
    idx[missing]=0
    val=np.clip((np.rint(light).astype(int)*60+512)>>10,0,15)
    packed=(idx<<4)|val
    rr,cc=np.where(obj)
    bbox=[2*cc.min(),2*rr.min(),2*cc.max()+1,2*rr.max()+1]
    # Point on the broad front face, in the left camera frame.
    x0=ox-b*.096
    z0=oz-a*.096
    point=np.rint(1000*np.array([x0,.225*c-z0*s,.225*s+z0*c])).astype(int)
    return packed,bbox,point


def overlay(packed,bbox,point,fps=42,live=True,zones=(0,1,2,1,0)):
    art=Art()
    art.tiles()
    p=art.image
    p[p==LIGHT]=13 if live else 11
    for j,val in enumerate(zones):p[p==ZONE+j]=(13,11,12,8)[val if live else 3]
    p[p==DIGIT]=0
    font=numbers()
    def digits(x,y,string,base=16):
        for j,char in enumerate(string):
            idx="0123456789+- ".index(char)
            p[y:y+32,x+16*j:x+16*j+16]=base+font[idx]
    digits(896,16,("%2d"%fps if live and fps is not None else "--"),32)
    for j,offset in enumerate((64,256,448)):
        digits(offset,656,(("%+5d" if j<2 else "%5d")%point[j]
            if point is not None and live else "  -  "))
    image=np.array(colors(),np.uint32)[p]
    core=image[120:600]
    if not live:
        core[:]=HEAT[0]
        return image
    pixels=np.repeat(np.repeat(packed,2,axis=1),2,axis=0)
    core[:,:640]=(pixels&15)*0x111111
    core[:,640:]=np.array(HEAT,np.uint32)[pixels>>4]
    if point is not None:
        l,t,r,b=bbox
        for x in (slice(l,l+2),slice(r-1,r+1)):
            for y in (slice(t,t+16),slice(b-15,b+1)):core[y,x]=0x4ae1c0
        for x in (slice(l,l+16),slice(r-15,r+1)):
            for y in (slice(t,t+2),slice(b-1,b+1)):core[y,x]=0x4ae1c0
    return image


def save_raster(file,raster):
    def block(tag,data):
        return struct.pack(">I",len(data))+tag+data+struct.pack(">I",zlib.crc32(tag+data))
    h,w=raster.shape
    a=np.zeros((h,3*w+1),np.uint8)
    for k in range(3):a[:,k+1::3]=(raster>>(16-8*k))&255
    file.write_bytes(b"\x89PNG\r\n\x1a\n"
        +block(b"IHDR",struct.pack(">2I5B",w,h,8,2,0,0,0))
        +block(b"IDAT",zlib.compress(a.tobytes(),6))+block(b"IEND",b""))


if __name__=="__main__":
    target=ROOT/".sim_out/v11/display_ui"
    target.mkdir(parents=True,exist_ok=True)
    packed,bbox,point=make_scene()
    save_raster(target/"panel_synthetic.png",overlay(packed,bbox,point))
    print("Synthetic panel",bbox,point,target)
