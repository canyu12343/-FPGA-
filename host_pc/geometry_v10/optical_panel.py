"""Live VGA preview. The FPGA is the sole source of all displayed Q6 values.

F cycles among within-frame corroboration, two consecutive confirmations and
the previous within-frame local rule. Time can only remove a coloured pixel.
Neither prior pixels nor estimates are ever inserted into a newer frame.
"""
from .row_panel import (RowPanel,cv2,np,X,Y,DW,DH,BG,BLUE,GREEN,YELLOW,SUB,FG,txt,aim,
                        HUES,render_eye,check_signal)
from . import q6_regions as cells

NAMES=("双目核对","连续两帧核对","局部支持")

class Current:
    """Cache for redraws. No temporal reuse across source, tick or frame gaps."""
    def __init__(self):self.reset()
    def reset(self):
        self.key=None
        self.when=None
        self.q=None
        self.use=None
        self.keep=None
    def select(self,f,q,c,l,r):
        key=(f["frame_id"],f["crc32"],f["certificate"]["tick"],f["seconds"],f["generation"])
        if self.key!=key:
            new=cells.select(cells.observe(l,r,q,c))
            previous=self.key
            continuous=bool(previous is not None and previous[4]==key[4] and ((key[0]-previous[0])&0xffffffff)==1 and
                0<key[3]-previous[3]<.10 and 0<((key[2]-previous[2])&0xffffffff)<2700000)
            self.keep=(new&self.use&(cv2.absdiff(q,self.q)<=64) if continuous
                       else np.zeros_like(new))
            self.q=q.copy()
            self.key=key
            self.use=new
            self.when=continuous
        return self.use,self.keep,self.when

class OpticalPanel(RowPanel):
    def __init__(self,epoch,view=0):
        super().__init__(epoch)
        if view not in range(3):raise ValueError("unknown view")
        self.check=view
        self.filter=Current()
        self.base[683:717,10:556]=BG
        txt(self.base,22,695,"1–5  视图    F  核对方式    R  原图    G  增亮    C  配色    Esc  退出",14,FG,True,528)
        self.last_policy=None
        self.last_single=None

    def key(self,k):
        if k in (70,102):
            self.check=(self.check+1)%3
            if self.check==2 or self.mode!=0:self.filter.reset()
            self.mode=0
            return True
        ok=super().key(k)
        if ok and self.mode:self.filter.reset()
        return ok

    def draw(self,f,metrics,received,lost):
        if self.mode or self.check==2:
            self.filter.reset()
            m,pct=super().draw(f,metrics,received,lost)
            self.last_single=None
            self.last_policy=None if self.mode else 2
            if not self.mode:
                m[62:88,X:X+465]=BG
                txt(m,X,68,"局部支持    /    校正左目底图",15,FG,True,430)
            return m,pct
        if tuple(f[k] for k in ("width","height","calib_id","cfg_epoch","frac","flags"))!=(640,480,0,self.epoch,6,13):
            raise ValueError("expected a verified nonmetric VGA row grid")
        left,right,l,r,q,c=(np.ascontiguousarray(f[k]) for k in
                           ("raw_left","raw_right","left","right","disp_q","conf"))
        if any(p.shape!=(480,640) or p.dtype!=np.uint8 for p in (left,right,l,r,c)):
            raise ValueError("bad VGA plane")
        seq=f["frame_id"]
        cert=f["certificate"]
        key=(seq,f["crc32"])
        if key!=self.last_key:
            if self.last_key is None or ((seq-self.last_key[0])&0xffffffff)!=1:self.low=False
            self.signal=check_signal(left,right,self.low)
            self.low=self.signal[0]
            self.last_key=key
        low,dim,glare,av,bv=self.signal
        single,keep,consecutive=self.filter.select(f,q,c,l,r)
        valid=single if self.check==0 else keep
        self.last_policy=self.check
        pct=lambda v:float(cv2.countNonZero(v.view("u1")))*100./v.size
        self.last_single=pct(single)
        cover=self.last_single if not self.check else pct(valid)
        self.counts=dict(mode=0,dark=dim,saturated=glare,supported_pct=cover)
        m=self.base.copy()
        alert=cert["loc_error"]
        status="光线过暗" if dim else "高光溢出" if glare else "定位无效" if alert else "非计量预览"
        txt(m,425,23,f"#{seq}",17,FG,True,182)
        txt(m,615,22,status,17,YELLOW if alert or dim or glare else SUB,True,203)
        txt(m,1256,21,f"完整接收 {metrics[0]:.1f}    显示 {metrics[1]:.1f} FPS",19,GREEN,True,400,True)
        style=("暗部增亮" if low else "增亮") if self.boost else "线性"
        kind="原图" if self.raw else "行校正"
        txt(m,22,68,kind+"   /   "+style,15,BLUE,True,161)
        txt(m,406,69,f"中心亮度     L {av:.0f}     R {bv:.0f}",14,SUB,False,215,True)
        back=render_eye(l,self.boost,low)
        for i,z in enumerate((left,right) if self.raw else (l,r)):
            eye=back if i==0 and not self.raw else render_eye(z,self.boost,low)
            y=Y+296*i
            target=m[y:y+288,22:406]
            cv2.cvtColor(cv2.resize(eye,(384,288),interpolation=cv2.INTER_AREA),cv2.COLOR_GRAY2BGR,dst=target)
            target[:26,:33]=self.labels[i]
        # Fixed neutral context under the exact colour table. No blended distances.
        shade=back if low else cv2.convertScaleAbs(back,alpha=.77)
        tile=cv2.cvtColor(shade,cv2.COLOR_GRAY2BGR)
        cv2.copyTo(np.take(self.lut,q,axis=0,mode="clip"),valid.view("u1"),tile)
        cv2.resize(tile,(DW,DH),dst=m[Y:Y+DH,X:X+DW],interpolation=cv2.INTER_NEAREST_EXACT)
        m[Y:Y+DH,1209:1219]=self.bar
        txt(m,1226,68,"px",14,SUB)
        for i,label in enumerate(self.labels_px):txt(m,1228,Y+3+i*(DH-19)//4,label,13,FG)
        txt(m,X,68,"FPGA 视差    /    "+NAMES[self.check],15,FG,True,480)
        txt(m,1200,68,f"着色 {cover:.1f}%     {HUES[self.index][0]}",15,BLUE,True,226,True)
        if self.uv is not None:
            x,y=self.uv
            aim(m,X+int((x+.5)*DW/640),Y+int((y+.5)*DH/480))
            code=int(q[y,x])
            v=f"{code/64.:.3f} px" if 0<code<6144 else "无效"
            tag="已核对" if valid[y,x] else "未通过核对"
            msg=f"({x}, {y})    Q6 {code}     {v}     0x{int(c[y,x]):02X}      {tag}"
        elif dim:msg="光信号过弱，请给桌面均匀补光。灰底来自校正后的左目。"
        elif self.check and not consecutive:msg="等待相邻两帧确认，当前显示左目。"
        elif cover<3:msg="有效纹理太少，请检查照明和双目重叠区域。"
        elif self.check:msg="只显示连续两帧均支持的当前值。运动边缘可能暂时变灰。"
        else:msg="彩色点为当前帧核对通过的 FPGA 视差，灰底为左目。单击取样。"
        txt(m,567,695,msg,16,FG,True,680)
        txt(m,567,719,f"行差 {cert['skew_lines']:+.2f}     精化 {100.*np.count_nonzero(c&128)/c.size:.1f}%"
              f"     收齐 {received:,}     不完整 {lost:,}",14,SUB,False,683)
        return m,cover
