"""View only. The right pane samples current Q6 at the decoded raster location.

The two eyes use the same deterministic tone curve. No filled or synthetic
depth can enter the supported overlay. The diagnostic pane still exposes all
numeric codes for fault finding, independent of the exposure warning.
"""
from .stream_dashboard import (X,Y,DW,DH,H,W,point,mark,signed_support,cv2,np,txt,colors,
                               aim,FG,SUB,BG,GREEN,YELLOW,BLUE,LINE,DARK,PANEL,HUES)
from udp_contest_v9 import reliable

Z=np.arange(256,dtype="f")
# Signal is measured *before* mapping. A single shared curve preserves the
# order and relative visibility of equal grey levels from the two sensors.
MILD=np.rint(255*np.log1p(Z/36)/np.log1p(255/36)).astype("u1")
SHADOW=np.rint(255*np.log1p(Z/1.9)/np.log1p(255/1.9)).astype("u1")
AMBER=(103,181,250)
MODES=("证据叠加","原始视差","左目放大","右目放大")
def stats(a):
    # Use a regular subset of the hardware's raw central support.
    crop=a[48:432:4,64:576:4]
    return float(crop.mean()),float(np.count_nonzero(crop<16))/crop.size,float(np.count_nonzero(crop>=248))/crop.size


def render_eye(a,on,low):
    if not on:return a
    if not low:return cv2.LUT(a,MILD)
    # Filter only the displayed intensity. Edges and a change of exposure
    # cannot leave a trail from a previously displayed frame.
    img=cv2.LUT(a,SHADOW)
    return cv2.addWeighted(cv2.GaussianBlur(img,(5,5),.92),.70,img,.30,0.)


def check_signal(left,right,low=False):
    a,b=stats(left),stats(right)
    central=max(a[0],b[0])
    dark=central<(52 if low else 33)
    dim=central<22 and min(a[1],b[1])>.65
    glare=max(a[2],b[2])>=.125
    return dark,dim,glare,a[0],b[0]


class SignalPanel:
    def __init__(self):
        self.low=False
        self.uv=None
        self.boost=True
        self.mode=0
        self.index=1
        self.palette()
        self.last_key=None
        self.signal=None
        self.base=np.full((H,W,3),BG,dtype="u1")
        b=self.base
        b[15:45,22:26]=GREEN
        txt(b,37,16,"OmniStereo",26,FG,True)
        txt(b,223,23,"PG200     /     双目实况",16,SUB,True)
        b[58,22:-22]=LINE
        b[680,22:-22]=LINE
        txt(b,22,696,"D  视图     G  提亮     C  色表     单击取样     Esc  退出",15,FG,True,520)
        txt(b,22,719,"VGA     /     D96    Q6      ·      未加载标定，测距已停用",14,SUB,False,535)
        for y in (Y,Y+296):
            b[y:y+288,22:406]=DARK
        b[Y:Y+DH,X:X+DW]=DARK
        self.labels=[]
        for s in ("L","R"):
            tile=np.full((26,33,3),PANEL,dtype="u1")
            txt(tile,11,7,s,14,FG,True)
            self.labels.append(tile)
        self.counts={}

    @property
    def inspection(self):
        return self.mode!=0

    def palette(self):
        self.lut,self.ramp,self.labels_px=colors(None,self.index)
        self.bar=cv2.resize(self.ramp[::-1,None,:],(10,DH),interpolation=cv2.INTER_NEAREST)

    def key(self,k):
        if k in (ord("g"),ord("G")):self.boost=not self.boost
        elif k in (ord("d"),ord("D")):
            self.mode=(self.mode+1)%4
            self.uv=None
        elif k in (ord("c"),ord("C")):
            self.index=(self.index+1)%len(HUES)
            self.palette()
        elif k in (ord("1"),ord("2"),ord("3"),ord("4")):
            self.mode=k-ord("1")
            self.uv=None
        else:return False
        return True

    def idle(self):
        b=self.base.copy()
        txt(b,615,335,"等待完整双目帧",26,FG,True)
        txt(b,612,385,"千兆网     /     UDP 52010",17,SUB)
        return b

    def draw(self,f,metrics,received,lost):
        if (f["width"],f["height"],f["calib_id"],f["cfg_epoch"],f["frac"],f["flags"])!=(640,480,0,1,6,13):
            raise ValueError("diagnostic identity mode only")
        a,b,q,c=[np.ascontiguousarray(f[k]) for k in ("raw_left","raw_right","disp_q","conf")]
        if a.shape!=b.shape or a.shape!=q.shape or a.shape!=c.shape or a.shape!=(480,640):
            raise ValueError("wrong dimensions")
        seq=f["frame_id"]
        key=(seq,f["crc32"])
        if self.last_key!=key:
            if self.last_key is None or (seq-self.last_key[0])&0xffffffff!=1:self.low=False
            self.signal=check_signal(a,b,self.low)
            self.low=self.signal[0]
            self.last_key=key
        low,dim,flare,m1,m2=self.signal
        ll=render_eye(a,self.boost,low)
        rr=render_eye(b,self.boost,low)
        m=self.base.copy()
        for i,z in enumerate((ll,rr)):
            y=Y+i*296
            small=cv2.resize(z,(384,288),interpolation=cv2.INTER_AREA)
            cv2.cvtColor(small,cv2.COLOR_GRAY2BGR,dst=m[y:y+288,22:406])
            m[y:y+26,22:55]=self.labels[i]
        label="低照提亮" if low else "双目提亮"
        txt(m,22,68,label if self.boost else "原始灰度",15,BLUE,True)
        txt(m,406,69,f"中心灰度     L {m1:.0f}     R {m2:.0f}",14,SUB,False,259,True)
        txt(m,425,23,f"#{seq}",17,FG,True,176)
        alert=f["certificate"]["loc_error"]
        status,color=("定位无效",YELLOW) if alert else ("诊断网格",SUB)
        if dim:status,color="光线过暗，请补光",AMBER
        elif flare:status,color="高光溢出",AMBER
        txt(m,615,22,status,17,color,True,220)
        txt(m,1256,21,f"完整接收 {metrics[0]:.1f}    显示 {metrics[1]:.1f} FPS",19,GREEN,True,391,True)
        refined=np.count_nonzero(c&128)/c.size
        if self.mode==0:
            mask=signed_support(q,c)
        elif self.mode==1:
            mask=(q>0)&(q<6144)
        else:mask=None
        if mask is not None:
            n=cv2.countNonZero(mask.view("u1"))
            if self.mode==0:
                # Do not dim a dark scene a second time. Grey is left-eye
                # context only. Exact Q6 colours are copied on supported sites.
                art=cv2.cvtColor(ll if low else cv2.convertScaleAbs(ll,alpha=.72),cv2.COLOR_GRAY2BGR)
                if n:
                    tile=np.take(self.lut,q,axis=0,mode="clip")
                    cv2.copyTo(tile,mask.view("u1"),art)
            else:
                art=np.take(self.lut,q,axis=0,mode="clip")
            cv2.resize(art,(DW,DH),dst=m[Y:Y+DH,X:X+DW],interpolation=cv2.INTER_NEAREST_EXACT)
            m[Y:Y+DH,1209:1219]=self.bar
            txt(m,1225,68,"px",14,SUB)
            for i,s in enumerate(self.labels_px):
                txt(m,1228,Y+3+i*(DH-19)//4,s,13,FG)
            msg="FPGA 视差   /   仅着色有局部支持的原码" if self.mode==0 else "原始视差   /   包含低置信点和填充值"
            txt(m,X,68,msg,15,FG,True,446)
            coverage=100*n/mask.size
            txt(m,1200,68,f"着色 {coverage:.1f}%     {HUES[self.index][0]}",15,BLUE,True,236,True)
        else:
            mono=ll if self.mode==2 else rr
            draw=cv2.resize(mono,(DW,DH),interpolation=cv2.INTER_LINEAR)
            cv2.cvtColor(draw,cv2.COLOR_GRAY2BGR,dst=m[Y:Y+DH,X:X+DW])
            coverage=0.
            txt(m,X,68,MODES[self.mode],15,FG,True)
            txt(m,1200,68,"灰度预览    /    640 × 480",14,BLUE,True,250,True)
        self.counts=dict(dark=dim,saturated=flare,mode=self.mode,supported_pct=coverage if not self.mode else None)
        if self.uv is not None:
            x,y=self.uv
            aim(m,X+int((x+.5)*DW/640),Y+int((y+.5)*DH/480))
            if mask is not None:
                code=int(q[y,x])
                d=f"{code/64:.3f} px" if 0<code<6144 else "无效"
                desc="有支持" if self.mode==0 and mask[y,x] else "未通过支持检查" if not self.mode else "原码"
                msg=f"({x}, {y})     Q6 {code}     {d}     0x{int(c[y,x]):02X}      {desc}"
            else:
                msg=f"({x}, {y})    {MODES[self.mode][:2]}原始灰度   {int((a if self.mode==2 else b)[y,x])}"
        elif self.mode in (2,3):
            msg="亮度处理只影响预览" if self.boost else "原始灰度预览"
        elif self.mode:
            msg="原始诊断视图，颜色不代表测量有效"
        elif dim:
            msg="信号不足，请照亮桌面和目标。灰阶为左目画面。"
        elif coverage<3:
            msg="视差支持不足，请检查照明、纹理和双目重叠"
        else:
            msg="灰阶为左目画面，视差数值来自当前 FPGA 帧"
        txt(m,567,695,msg,16,FG,True,680)
        loc="定位无效" if alert else "诊断模式"
        txt(m,567,719,f"{loc}     ZNCC 精化 {100*refined:.1f}%     收齐 {received:,}     不完整 {lost:,}",14,SUB,False,682)
        return m,coverage

