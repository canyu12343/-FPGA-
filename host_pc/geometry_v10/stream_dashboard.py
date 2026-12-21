"""Visual diagnostic of one verified OSC9 raster. No stored images or matching.

The same fixed curve applies to both eyes. Filtering only chooses which
FPGA measurements to expose in colour. Pixels are never borrowed from
another position or time. Neutral luminance is explicitly not a depth.
"""
from contest_view_v9 import (cv2,np,txt,colors,HUES,aim,FG,SUB,BG,GREEN,YELLOW,BLUE,LINE)
from udp_contest_v9 import reliable
W,H=1280,744
X,Y=432,90
DW,DH=768,576
DARK=(15,10,6)
PANEL=(39,30,21)
# A single fixed gain curve avoids pumping and keeps equal codes equal.
TONE=np.rint(255.*np.arcsinh(np.maximum(np.arange(256,dtype="f")-3.,0.)/6.)/np.arcsinh(42.)).astype("u1")
IDENT=np.arange(256,dtype="u1")
def gray(a,on):
    return cv2.LUT(a,TONE if on else IDENT)

def signed_support(q,c):
    # Quantisation here is strictly for the neighbourhood veto. Colours
    # and cursor values below always fetch the original subpixel sample.
    valid=reliable(q,c)
    d=cv2.convertScaleAbs(q,alpha=1./64)
    d[~valid]=0
    k=cv2.medianBlur(d,5)
    near=cv2.absdiff(d,k)<=2
    refine=cv2.boxFilter((valid & (c>=128)).astype('u1'),cv2.CV_16U,(5,5),
                         normalize=False,borderType=cv2.BORDER_CONSTANT)
    core=valid & near & (d>0) & (k>0) & (refine>=2)
    count=cv2.boxFilter(core.astype('u1'),cv2.CV_16U,(7,7),normalize=False,borderType=cv2.BORDER_CONSTANT)
    return core & (count>=17)

def point(x,y):
    if X<=x<X+DW and Y<=y<Y+DH:
        return int((x-X+.5)*640/DW),int((y-Y+.5)*480/DH)

class CameraPanel:
    def __init__(self):
        self.uv=None
        self.boost=True
        self.inspection=False
        self.index=1
        self.palette()
        self.base=np.empty((H,W,3),"u1")
        self.base[:]=BG
        m=self.base
        m[16:45,22:27]=GREEN
        txt(m,39,16,"OmniStereo",26,FG,True)
        txt(m,223,24,"PG200   /   双目实况",16,SUB,True)
        m[59,22:-22]=LINE
        for i,label in enumerate(("左目  L","右目  R")):
            v=Y+i*296
            m[v:v+288,22:406]=DARK
            m[v:v+32,22:99]=PANEL
            txt(m,33,v+9,label,14,FG,True)
        m[Y:Y+DH,X:X+DW]=DARK
        m[680,22:-22]=LINE
        txt(m,22,695,"G 亮度    D 视差模式    C 色表    单击查看原码    Esc 退出",15,SUB,False,530)
        txt(m,22,719,"未标定    /    无毫米值    /    暗灰区域不代表距离",14,YELLOW,False,535)
        txt(m,X+DW+16,69,"px",14,SUB)
        for i,label in enumerate(("96","54","24","6","0")):
            txt(m,1228,Y+3+i*(DH-19)//4,label,13,FG)
        self.frozen=False

    def palette(self):
        self.lut,self.ramp,_=colors(None,self.index)
    def key(self,k):
        if k in (ord("g"),ord("G")):self.boost=not self.boost
        elif k in (ord("d"),ord("D")):self.inspection=not self.inspection
        elif k in (ord("c"),ord("C")):
            self.index=(self.index+1)%len(HUES)
            self.palette()
        else:return False
        return True

    def idle(self):
        m=self.base.copy()
        txt(m,660,330,"等待完整双目帧",28,FG,True)
        txt(m,660,385,"千兆网    /    UDP 52010",18,SUB)
        return m

    def draw(self,f,metrics,received,lost):
        if (f["width"],f["height"],f["calib_id"],f["frac"],f["flags"])!=(640,480,0,6,13):
            raise ValueError("identity mode only")
        m=self.base.copy()
        a,b,q,c=[np.ascontiguousarray(f[k]) for k in ("raw_left","raw_right","disp_q","conf")]
        ll=gray(a,self.boost)
        rr=gray(b,self.boost)
        for i,z in enumerate((ll,rr)):
            v=Y+i*296
            small=cv2.resize(z,(384,288),interpolation=cv2.INTER_AREA)
            cv2.cvtColor(small,cv2.COLOR_GRAY2BGR,dst=m[v:v+288,22:406])
            m[v:v+32,22:99]=self.base[v:v+32,22:99]
        txt(m,22,68,"双目亮度增强    /    仅预览" if self.boost else "相机原始灰度",15,BLUE,True)
        txt(m,406,68,"640 × 480",14,SUB,False,135,True)
        txt(m,425,23,f"#{f['frame_id']}     D96   /   Q6",16,FG,True,244)
        txt(m,1256,21,f"完整接收 {metrics[0]:.1f}    显示 {metrics[1]:.1f} FPS",19,GREEN,True,389,True)
        if f["certificate"]["loc_error"]:txt(m,690,24,"定位无效",15,YELLOW,True)
        tile=np.take(self.lut,q,axis=0,mode="clip")
        if self.inspection:
            mask=(q>0)&(q<6144)
            art=tile
            mode="FPGA 原视差    /    含低置信点"
        else:
            mask=signed_support(q,c)
            art=cv2.cvtColor(cv2.convertScaleAbs(ll,alpha=.60),cv2.COLOR_GRAY2BGR)
            cv2.copyTo(tile,mask.view("u1"),art)
            mode="可信视差叠加    /    灰色为左目底图"
        coverage=100.*np.count_nonzero(mask)/mask.size
        txt(m,X,68,mode,15,FG,True)
        txt(m,1200,68,f"着色 {coverage:.1f}%     {HUES[self.index][0]}",14,BLUE,True,250,True)
        cv2.resize(art,(DW,DH),dst=m[Y:Y+DH,X:X+DW],interpolation=cv2.INTER_NEAREST_EXACT)
        m[Y:Y+DH,1209:1219]=cv2.resize(self.ramp[::-1,None,:],(10,DH),interpolation=cv2.INTER_NEAREST)
        if self.uv is not None:
            x,y=self.uv
            aim(m,X+int((x+.5)*DW/640),Y+int((y+.5)*DH/480))
            code=int(q[y,x])
            text=f"{code/64.:.3f} px" if 0<code<6144 else "无视差"
            txt(m,578,694,f"({x}, {y})   Q6 {code}   {text}   置信码 0x{int(c[y,x]):02X}",16,FG,True,656)
        else:
            txt(m,578,694,"彩色只取板上视差     已过滤孤立点" if not self.inspection else
                "检查原始视差     颜色不代表置信度",16,FG,True,655)
        txt(m,578,719,f"收齐 {received:,}    缺包帧 {lost:,}     同步偏差 {f['certificate']['skew_lines']:+.3f} 行",14,SUB,False,649)
        return m,coverage

def mark(m,age,seq,stale):
    m[6:55,416:]=BG
    m[683:,568:]=BG
    if stale:
        txt(m,425,21,"已暂停    /    上一完整帧",19,YELLOW,True)
        txt(m,1256,21,f"#{seq}      已停留 {age:.1f} 秒",19,YELLOW,True,387,True)
        txt(m,578,697,"暂时没有完整数据，读数已停用",17,YELLOW,True)
    else:
        txt(m,425,22,f"#{seq}     D96   /   Q6",16,FG,True,260)
        txt(m,1256,22,f"上一帧    {round(1000*age)} ms",17,SUB,True,300,True)
        txt(m,578,697,"等待下一完整帧",16,SUB)

