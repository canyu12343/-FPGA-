"""Stereo viewfinder strip compiled from local glyphs. No camera data."""
from panel_art import Art, numbers, DIGIT
import hashlib
import numpy as np

LEFT,RIGHT=200,201


class Duo(Art):
    def header(self):
        self.logo(26,12)
        self.text(81,32,"OmniStereo",33,16,True,True)
        self.box(282,18,1,28,3)
        self.text(305,33,"双目取景",22,16,True)
        self.text(422,33,"PG200",17,32,True,True)
        self.text(777,32,"输入",17,48)
        self.text(837,32,"640 × 480",21,16,True,True)
        self.box(1000,19,1,26,3)
        self.text(1028,33,"HDMI",18,48,True,True)
        self.text(1108,32,"720p",21,16,True,True)
        self.text(1180,32,"60 Hz",21,16,True,True)
        self.box(0,64,1280,1,3)
        self.box(639,65,2,55,3)
        for j in range(2):
            off=j*640
            self.rounded(off+25,79,5,24,2,4+j)
            self.text(off+44,91,("左目实拍","右目实拍")[j],22,64,True)
            self.text(off+165,92,("LEFT    /    RGB565","RIGHT    /    RGB565")[j],16,80,False,True)
            self.rounded(off+416,86,10,10,5,LEFT+j)
            self.text(off+438,92,"新帧率",17,80)
            self.box(off+512,76,32,32,DIGIT)
            self.text(off+556,92,"FPS",17,80,True,True)
            self.box(off,118,640,2,4+j)

    def footer(self):
        self.box(0,600,1280,1,3)
        self.box(639,617,1,88,3)
        for j in range(2):
            off=640*j
            self.text(off+28,629,"平均亮度",19,16,True)
            self.box(off+32,656,48,32,DIGIT)
            self.text(off+94,672,"/ 255",17,48,False,True)
            self.box(off+180,626,1,70,3)
            self.text(off+213,629,"横向亮度分布",17,16,True)
            self.text(off+606,629,"从左到右",15,48,False,False,"right")
            for i in range(40):
                self.box(off+209+i*10,644,7,53,208+i)
            for row in (644,670,696):
                for i in range(40):
                    self.box(off+216+i*10,row,2,1,3)


def tables():
    design=Duo()
    grid,tiles=design.tiles()
    if not 0<len(tiles)<=1024:raise ValueError("tile limit")
    pixels=np.zeros((1024,8,8),np.uint8)
    pixels[:len(tiles)]=tiles
    def emit(a,n):
        return ("\n".join(format(int(v),"0"+str(n)+"x") for v in a.flat)+"\n").encode("ascii")
    values={"duo_map.hex":emit(grid,3),"duo_atlas.hex":emit(pixels,2),
            "duo_digits.hex":emit(numbers(),1)}
    return values,len(tiles)


if __name__=="__main__":
    files,n=tables()
    print(n,{k:hashlib.sha256(v).hexdigest()[:12] for k,v in files.items()})
