"""Live nonmetric vertical-alignment viewer. Camera bytes and FPGA Q6 are immutable."""
from .signal_panel import (SignalPanel,render_eye,check_signal,signed_support)
from .stream_dashboard import (cv2,np,txt,HUES,aim,FG,SUB,BG,GREEN,YELLOW,BLUE,LINE,
                               W,H,X,Y,DW,DH,DARK,PANEL)
MODES=("可信视差叠加","全部视差码","左目放大","右目放大","双目行线对照")

class RowPanel(SignalPanel):
    def __init__(self,epoch):
        if type(epoch)!=int or not 2<=epoch<=255:raise ValueError("diagnostic row epoch required")
        super().__init__()
        self.epoch=epoch
        self.raw=False
        self.base[0:57,211:]=BG
        txt(self.base,225,23,"PG200    /    行校正",16,SUB,True,182)
        self.base[684:]=BG
        txt(self.base,22,695,"1–5  视图    R  原图 / 校正    G  提亮    C  色表    Esc  退出",15,FG,True,537)
        txt(self.base,22,719,f"640 × 480    /    D96   Q6     ·     网格 {epoch}     ·     未标定，测距关闭",14,SUB,False,538)
        self.labels=[]
        for title in ("左","右"):
            patch=np.full((26,33,3),PANEL,"u1")
            txt(patch,9,5,title,14,FG,True)
            self.labels.append(patch)
        self.mode=0

    def key(self,k):
        if k in (82,114):
            self.raw=not self.raw
            self.uv=None
            return True
        if k in (68,100,53):
            self.mode=4 if k==53 else (self.mode+1)%5
            self.uv=None
            return True
        return super().key(k)

    def draw(self,f,metrics,received,lost):
        if (f["width"],f["height"],f["calib_id"],f["cfg_epoch"],f["frac"],f["flags"])!=(640,480,0,self.epoch,6,13):
            raise ValueError("not the locked row image")
        seq=f["frame_id"]
        key=(seq,f["crc32"])
        a,b,q,c=[np.ascontiguousarray(f[k]) for k in ("raw_left","raw_right","disp_q","conf")]
        if any(x.shape!=(480,640) for x in (a,b,q,c,f["left"],f["right"])):raise ValueError("bad raster")
        if key!=self.last_key:
            if self.last_key is None or (seq-self.last_key[0])&0xffffffff!=1:self.low=False
            self.signal=check_signal(a,b,self.low)
            self.low=self.signal[0]
            self.last_key=key
        low,dim,glare,av,bv=self.signal
        show=[a,b] if self.raw else [np.ascontiguousarray(f[t]) for t in ("left","right")]
        l,r=(render_eye(k,self.boost,low) for k in show)
        m=self.base.copy()
        alert=f["certificate"]["loc_error"]
        txt(m,425,23,f"#{seq}",17,FG,True,182)
        warning="光线过暗" if dim else ("高光溢出" if glare else ("定位无效" if alert else "非计量预览"))
        txt(m,615,22,warning,17,YELLOW if alert or glare or dim else SUB,True,203)
        txt(m,1256,21,f"完整接收 {metrics[0]:.1f}    显示 {metrics[1]:.1f} FPS",19,GREEN,True,400,True)
        choice="原图" if self.raw else "行校正"
        style=("低照提亮" if low else "提亮") if self.boost else "线性"
        txt(m,22,68,choice+"   /   "+style,15,BLUE,True,161)
        txt(m,406,69,f"中心亮度     L {av:.0f}     R {bv:.0f}",14,SUB,False,215,True)
        for i,a0 in enumerate((l,r)):
            at=Y+296*i
            target=m[at:at+288,22:406]
            cv2.cvtColor(cv2.resize(a0,(384,288),interpolation=cv2.INTER_AREA),cv2.COLOR_GRAY2BGR,dst=target)
            target[:26,:33]=self.labels[i]
        mask=None
        coverage=0.
        place=m[Y:Y+DH,X:X+DW]
        title=MODES[self.mode]
        if self.mode in (0,1):
            mask=signed_support(q,c) if not self.mode else (q>0)&(q<6144)
            coverage=float(cv2.countNonZero(mask.view("u1")))*100/mask.size
            if not self.mode:
                # Left context is ALWAYS in the actual Q6 coordinate system.
                grey=render_eye(np.ascontiguousarray(f["left"]),self.boost,low) if self.raw else l
                tile=cv2.cvtColor(grey if low else cv2.convertScaleAbs(grey,alpha=.72),cv2.COLOR_GRAY2BGR)
                title+="    /    校正左目底图"
            else:
                tile=np.zeros((480,640,3),np.uint8)
                title+="    /    含填充值及低置信度点"
            cv2.copyTo(np.take(self.lut,q,axis=0,mode="clip"),mask.view("u1"),tile)
            cv2.resize(tile,(DW,DH),dst=place,interpolation=cv2.INTER_NEAREST_EXACT)
            m[Y:Y+DH,1209:1219]=self.bar
            txt(m,1226,68,"px",14,SUB)
            for i,label in enumerate(self.labels_px):txt(m,1228,Y+3+i*(DH-19)//4,label,13,FG)
            meta=f"着色 {coverage:.1f}%     {HUES[self.index][0]}"
        elif self.mode in (2,3):
            cv2.cvtColor(cv2.resize((l,r)[self.mode-2],(DW,DH)),cv2.COLOR_GRAY2BGR,dst=place)
            meta=choice+"    /    "+style
        else:
            # Same sensor row, adjacent eyes, two enlarged bands. These are
            # not aligned in x. An occlusion is allowed to differ between eyes.
            v=240 if self.uv is None else self.uv[1]
            y0=max(0,min(240,v-120))
            for i,im in enumerate((l,r)):
                dst=place[i*288:(i+1)*288]
                cv2.cvtColor(cv2.resize(im[y0:y0+240],(DW,288)),cv2.COLOR_GRAY2BGR,dst=dst)
                for yy in range(40,240,40):dst[round(yy*1.2),::3]=BLUE
                cy=int((v-y0+.5)*1.2)
                dst[cy,::2]=GREEN
                dst[0]=LINE
                dst[1:27,1:34]=self.labels[i]
            meta=choice+f"    /    第 {v} 行"
        txt(m,X,68,title,15,FG,True,486)
        txt(m,1200,68,meta,15,BLUE,True,224,True)
        self.counts=dict(dark=dim,saturated=glare,mode=self.mode,supported_pct=coverage if self.mode==0 else None)
        if self.mode==4:
            msg="同一行上方为左目，下方为右目。单击上半或下半选择行，R 对比原图。"
        elif self.uv is not None:
            x,y=self.uv
            aim(m,X+int((x+.5)*DW/640),Y+int((y+.5)*DH/480))
            if mask is not None:
                code=int(q[y,x])
                s=f"{code/64:.3f} px" if 0<code<6144 else "无效"
                desc=("有支持" if mask[y,x] else "未通过支持检查") if not self.mode else "原码"
                msg=f"({x}, {y})    Q6 {code}     {s}     0x{int(c[y,x]):02X}      {desc}"
            else:msg=f"({x}, {y})    {choice}    {title[:2]}灰度   {int(show[self.mode-2][y,x])}"
        elif self.mode>=2:msg="亮度调整仅影响预览，像素读数取自原始数据包"
        elif self.mode:msg="诊断视图。低置信和填充样本不可用于测量。"
        elif dim:msg="信号太弱，请给桌面均匀补光。灰底为校正后的左目。"
        elif coverage<3:msg="可信区域太少，请检查照明、纹理和双目重叠"
        else:msg="灰底为左目，彩色区域为有局部支持的 FPGA 视差。单击取样。"
        txt(m,567,695,msg,16,FG,True,680)
        refined=100.*np.count_nonzero(c&128)/c.size
        txt(m,567,719,f"行差 {f['certificate']['skew_lines']:+.2f}     精化 {refined:.1f}%     收齐 {received:,}     不完整 {lost:,}",14,SUB,False,683)
        return m,coverage
