"""Reference 1280x720 RGB frame formed from an independent OSC9 receipt."""
import zlib
from display_predict import METHODS,select,BLANK,np,require

GLYPHS={
    '0':(14,17,19,21,25,17,14),
    '1':(4,12,4,4,4,4,14),
    '2':(14,17,1,2,4,8,31),
    '3':(30,1,1,14,1,1,30),
    '4':(2,6,10,18,31,2,2),
    '5':(31,16,16,30,1,1,30),
    '6':(14,16,16,30,17,17,14),
    '7':(31,1,2,4,4,8,8),
    '8':(14,17,17,14,17,17,14),
    '9':(14,17,17,15,1,1,14),
    'A':(14,17,17,31,17,17,17),
    'C':(14,17,16,16,16,17,14),
    'D':(30,17,17,17,17,17,30),
    'E':(31,16,16,30,16,16,31),
    'G':(14,17,16,23,17,17,15),
    'I':(14,4,4,4,4,4,14),
    'L':(16,16,16,16,16,16,31),
    'M':(17,27,21,21,17,17,17),
    'N':(17,25,25,21,19,19,17),
    'O':(14,17,17,17,17,17,14),
    'P':(30,17,17,30,16,16,16),
    'Q':(14,17,17,17,21,18,13),
    'R':(30,17,17,30,20,18,17),
    'T':(31,4,4,4,4,4,4),
    'W':(17,17,17,21,21,27,17),
    'X':(17,17,10,4,10,17,17),
    'Y':(17,17,10,4,4,4,4),
    'Z':(31,1,2,4,8,16,31),
    '+':(0,4,4,31,4,4,0),
    '-':(0,0,0,31,0,0,0),
}
ZONE=[0x32c99e,0xffc459,0xff574c,0x8e9db3]


def palette():
    def color(v):
        b=v%64*4+(v%64)//16
        return [256*b+255,65535-b,65536*b+65280,16776960-b*256][v//64]
    return np.asarray([color(8*i+4) for i in range(30)]+[0],dtype=np.uint32)


def reference(f):
    c=f["certificate"]
    has=c["found"] and c["loc_ok"] and not c["loc_error"] and abs(c["x_mm"])<=9999 and abs(c["y_mm"])<=9999 and 0<c["z_mm"]<=9999
    d=np.full((720,1280),0x0b1622,dtype=np.uint32)
    d[83:89,32:616]=0x286860
    table=palette()
    d[80:92,720:1200]=np.repeat(table[:30],16)
    high=c["global_alert"]
    for i,code in enumerate(c["sectors"]):
        d[684:700,i*256+8:i*256+248]=ZONE[3 if high==3 else code]
    header=" PG200   RECT L       D96   Q6   ZNCC"
    footer=(" ROI  X%+05d  Y%+05d  Z%+05d  MM   RAW"%
            (c["x_mm"],c["y_mm"],c["z_mm"])) if has else " NO ROI                            RAW"
    for top,label in ((32,header),(640,footer)):
        for i,ch in enumerate(label):
            if ch==" ":continue
            ink=0x42efce if i<(6 if top==32 else 5) else 0xe2effb
            if top==640 and i>=35:ink=ZONE[high]
            for y,row in enumerate(GLYPHS[ch]):
                for bit in range(5):
                    if row&(16>>bit):
                        v,u=top+4*y,32*i+4*bit
                        d[v:v+4,u:u+4]=ink
    gray=f["left"].reshape(240,2,320,2).sum(axis=(1,3),dtype=np.int32)
    y=(gray*15+512)//1024
    q=dict(zip(METHODS,select(f),strict=True))["majority"].astype(np.int32)
    rank=np.where(q==BLANK,30,np.where(q<1024,q//64,np.where(q<3072,q//256+12,q//512+18)))
    tile=np.column_stack((y*0x111111,table[rank]))
    d[120:600]=np.repeat(np.repeat(tile,2,axis=0),2,axis=1)
    if has:
        for ax in ("0","1"):
            for ay in ("0","1"):
                dx,dy=1-2*int(ax),1-2*int(ay)
                for l in range(16):
                    for w in range(2):
                        for a,b in ((l,w),(w,l)):
                            x=c["x"+ax]+dx*a
                            y=c["y"+ay]+dy*b
                            if c["x0"]<=x<=c["x1"] and c["y0"]<=y<=c["y1"]:
                                d[y+120,x]=0x42efce
    rgb=d.astype(">u4").view(np.uint8).reshape(720,1280,4)[:,:,1:]
    require(rgb.shape==(720,1280,3),"render size")
    return zlib.crc32(rgb.tobytes())
