"""Compile the 720p header and footer from local fonts into tile and glyph ROMs.
No captured images or calibration are read. Only staged builds contain font data.
"""
from pathlib import Path
from functools import lru_cache
import os
import hashlib
import numpy as np
from PIL import ImageFont

ROOT=Path(__file__).resolve().parents[3]
FONT_DIR=Path(os.environ.get("PG200_PANEL_FONTS","C:/Windows/Fonts"))
BASE=[0x091420,0x102131,0x152b3b,0x273D50,0x4AE1C0,0x82BBFF,0xF1F7FC,0x9BB5CA,
      0x5F8099,0x123B39,0x1B354B,0xFFC361,0xFF7565,0x46E1AA,0x07111A,0x1B3041]
# Zero means missing. Bins 1..30 are ordered but not uniform in disparity.
HEAT=[0x06101A,0x1F2E62,0x243B7D,0x264A99,0x2B5FB4,0x3175D5,0x388FED,
      0x36A5F0,0x2CBBEA,0x1DCFD7,0x16D8C2,0x17DCAB,0x3CDE99,0x61DF87,
      0x83E074,0xA5E266,0xC8E65E,0xE2E963,0xF6E96C,0xFFE064,0xFFD15A,
      0xFFBF53,0xFFAB4D,0xFF9749,0xFF8349,0xFC704C,0xF55F50,0xE64E55,
      0xD83A54,0xC92A50,0xB9214B]
ZONE,LIGHT,DIGIT,METER=200,205,206,207


@lru_cache(None)
def font(size,bold,latin=False):
    if latin:
        names=("segoeuib.ttf","seguisb.ttf") if bold else ("seguisb.ttf","segoeui.ttf")
    else:
        names=(("HarmonyOS_Sans_SC_Bold.ttf","msyhbd.ttc","NotoSansSC-VF.ttf")
            if bold else ("HarmonyOS_Sans_SC_Regular.ttf","msyh.ttc","NotoSansSC-VF.ttf"))
    for name in names:
        if (FONT_DIR/name).exists():return ImageFont.truetype(str(FONT_DIR/name),size)
    raise RuntimeError("Install a local Chinese and Latin font or specify PG200_PANEL_FONTS")


def glyph(text,size,bold,latin):
    m=font(size,bold,latin).getmask(text,mode="L")
    raw=np.asarray(m,dtype=np.uint8).reshape(m.size[1],m.size[0])
    y,x=np.nonzero(raw)
    if not len(x):return np.zeros((1,1),dtype=np.uint8)
    return raw[min(y):max(y)+1,min(x):max(x)+1]


def rgb(n):return np.array([n>>16,(n>>8)&255,n&255],dtype=np.int32)


def blend(bg,fg,j):
    r,g,b=((rgb(bg)*(15-j)+rgb(fg)*j+7)//15).tolist()
    return (r<<16)|(g<<8)|b


def colors():
    pal=list(BASE)
    for bg,fg in [(0,6),(0,4),(0,7),(1,6),(1,7),(0,5),(1,4),(1,5),(1,8)]:
        pal.extend(blend(BASE[bg],BASE[fg],j) for j in range(16))
    assert len(pal)==160
    return pal+HEAT


class Art:
    def __init__(self):
        self.image=np.zeros((720,1280),dtype=np.uint8)
        self.image[64:120]=1

    def box(self,x,y,w,h,c):
        assert 0<=x<x+w<=1280 and 0<=y<y+h<=720
        self.image[y:y+h,x:x+w]=c

    def rounded(self,x,y,w,h,r,c):
        yy,xx=np.ogrid[:h,:w]
        dx=np.maximum(0,abs(xx+.5-w/2)-w/2+r)
        dy=np.maximum(0,abs(yy+.5-h/2)-h/2+r)
        self.image[y:y+h,x:x+w][dx*dx+dy*dy<=r*r]=c

    def text(self,x,cy,s,size=18,p=16,bold=False,latin=False,align="left"):
        mask=glyph(s,size,bold,latin)
        h,w=mask.shape
        x-={"center":w//2,"left":0,"right":w}[align]
        y=cy-h//2
        assert x>=0 and x+w<=1280 and y>=0 and y+h<=720,(x,cy,s)
        slot=self.image[y:y+h,x:x+w]
        a=((mask.astype(int)+8)//17).astype(np.uint8)
        slot[a>0]=a[a>0]+p

    def logo(self,x,y):
        for j in range(18):
            width=2*min(j,17-j)+3
            self.box(x+20-width,y+j,2*width,1,6 if j<9 else 7)
        for i in range(19):
            self.box(x+i,y+11+i//2,1,19,4)
            self.box(x+21+i,y+11+(18-i)//2,1,19,5)
        self.box(x+6,y+20,3,10,9)
        self.box(x+31,y+20,3,10,10)

    def header(self):
        self.logo(26,12)
        self.text(81,32,"OmniStereo",33,16,True,True)
        self.box(282,18,1,28,3)
        self.text(305,33,"双目三维测量",22,16,True)
        self.text(466,33,"PG200",17,32,True,True)
        self.rounded(786,26,12,12,6,LIGHT)
        self.text(810,32,"新帧率",18,48,True)
        self.box(896,16,32,32,DIGIT)
        self.text(936,32,"FPS",17,48,True,True)
        self.box(1000,19,1,26,3)
        self.text(1028,33,"HDMI",18,48,True,True)
        self.text(1108,32,"720p",21,16,True,True)
        self.text(1180,32,"60 Hz",21,16,True,True)
        self.box(0,64,1280,1,3)
        self.box(639,65,2,55,3)
        for i in range(2):
            p=i*640
            self.rounded(p+25,79,5,24,2,4+i)
            self.text(p+44,91,("左目校正","视差热图")[i],22,64,True)
            self.text(p+153,92,("RECTIFIED","D96   /   Q6")[i],16,80,False,True)
        self.text(614,92,"640 × 480   /   VGA",17,80,False,True,"right")
        self.text(953,92,"远",17,80,True)
        for j in range(30):self.box(982+8*j,86,8,11,161+j)
        self.text(1236,92,"近",17,80,True)
        self.box(0,118,640,2,4)
        self.box(640,118,640,2,5)

    def footer(self):
        self.box(0,600,1280,1,3)
        self.box(639,617,1,86,3)
        self.text(26,629,"候选点坐标",20,16,True)
        self.text(148,629,"左相机坐标系",16,48)
        self.text(611,629,"单位  mm",16,48,False,False,"right")
        for x,axis in zip((32,224,416),"XYZ"):
            self.text(x,672,axis,23,32,True,True)
            self.box(x+32,656,80,32,DIGIT)
        for x in (188,380):self.box(x,660,1,24,3)
        self.text(667,629,"五区预警",20,16,True)
        for j,(name,c) in enumerate(zip(("正常","注意","近距","未知"),(13,11,12,8))):
            x=956+80*j
            self.rounded(x,624,10,10,5,c)
            self.text(x+17,629,name,16,48)
        for i,label in enumerate(("左","左前","正前","右前","右")):
            x=667+120*i
            self.text(x+53,667,label,18,16,True,False,"center")
            self.rounded(x,688,106,8,4,ZONE+i)

    def tiles(self):
        self.header()
        self.footer()
        picture=np.vstack((self.image[:120],self.image[600:]))
        atlas=[]
        indices={}
        tilemap=np.zeros((32,256),dtype=np.uint16)
        for y in range(30):
            for x in range(160):
                tile=picture[8*y:8*y+8,8*x:8*x+8]
                key=tile.tobytes()
                if key not in indices:
                    indices[key]=len(atlas)
                    atlas.append(tile.copy())
                tilemap[y,x]=indices[key]
        return tilemap,np.array(atlas)


def numbers():
    packed=np.zeros((16,32,16),dtype=np.uint8)
    for index,code in enumerate("0123456789+-"):
        a=glyph(code,26,True,True)
        h,w=a.shape
        if w>16 or h>32:raise ValueError("digit width")
        y,x=(32-h)//2,(16-w)//2
        packed[index,y:y+h,x:x+w]=((a.astype(int)+8)//17)
    return packed


def contents():
    design=Art()
    grid,pixels=design.tiles()
    layers=1<<(len(pixels)-1).bit_length()
    if layers>2048:raise ValueError("tile budget")
    data=np.zeros((layers,8,8),dtype=np.uint8)
    data[:len(pixels)]=pixels
    def hexfile(a,n):
        return ("\n".join(format(int(x),"0"+str(n)+"x") for x in a.flat)+"\n").encode("ascii")
    files={"ui_map.hex":hexfile(grid,3),"ui_atlas.hex":hexfile(data,2),
           "ui_digits.hex":hexfile(numbers(),1)}
    lines=["%d:swatch=24'h%06x;"%(i,x) for i,x in enumerate(colors())]
    shades=["%d:shade_v16=24'h%06x;"%(i,x) for i,x in enumerate(HEAT)]
    return files, len(pixels), layers, "\n".join(lines), "\n".join(shades)


if __name__=="__main__":
    files,n,levels,_,_=contents()
    print(n,levels,{k:hashlib.sha256(v).hexdigest()[:12] for k,v in files.items()})
