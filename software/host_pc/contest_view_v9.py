"""Rendering only. All values come from the OSC9 frame attached to the panel."""
from workstation_depth_v9 import cv2,np
from contest_geometry_v9 import at_pixel,measured_points,bound_model
from contest_record_v9 import sample_id
from udp_contest_v9 import reliable
from PIL import ImageFont,Image,ImageDraw
from functools import lru_cache
from pathlib import Path
import os,math

BG=(25,19,13)
CARD=(40,30,22)
DARK=(16,11,7)
LINE=(67,55,42)
FG=(248,244,235)
SUB=(190,171,144)
GREEN=(184,230,64)
YELLOW=(92,199,254)
RED=(101,107,249)
BLUE=(248,184,104)
INK=(33,28,12)
HUES=[("Turbo",cv2.COLORMAP_TURBO),("Viridis",cv2.COLORMAP_VIRIDIS),("Inferno",cv2.COLORMAP_INFERNO)]
STATES=[("畅通",GREEN),("注意",YELLOW),("接近",RED),("未知",SUB)]
W,H=1600,1000
CLOUD_W,CLOUD_H=1280,788
DEPTH=(729,134,800,600)
SMALL=((32,160,320,240),(366,160,320,240),(32,472,320,240),(366,472,320,240))
FONTS=Path(os.environ.get("WINDIR","C:/Windows"))/"Fonts"


@lru_cache(maxsize=24)
def font(px,bold):
    return ImageFont.truetype(str(FONTS/("msyhbd.ttc" if bold else "msyh.ttc")),px)


@lru_cache(maxsize=720)
def glyph(s,px,bold,color):
    f=font(px,bold)
    x,y,r,b=f.getbbox(s)
    w,h=max(1,r-x),max(1,b-y)
    m=Image.new("L",(w,h))
    ImageDraw.Draw(m).text((-x,-y),s,font=f,fill=255)
    mask=np.asarray(m,dtype="uint16")[:,:,None]
    return (mask*np.asarray(color,dtype="uint16"),255-mask)


def txt(im,x,y,s,px=18,color=FG,bold=False,limit=None,right=False):
    # Coordinates refer to ink top, independent of Chinese/Latin ascender metrics.
    s=str(s)
    if not s.strip():return
    if limit:
        f=font(px,bold)
        if f.getlength(s)>limit-2:
            lo,hi=0,len(s)
            while lo+1<hi:
                k=(lo+hi)//2
                if f.getlength(s[:k]+"…")<=limit-2:lo=k
                else:hi=k
            s=s[:lo]+"…"
    fg,alpha=glyph(s,px,bold,color)
    h,w=alpha.shape[:2]
    if right:x-=w
    if x<0 or y<0 or x+w>im.shape[1] or y+h>im.shape[0]:raise ValueError(f"text reflow: {x} {y} {s}")
    part=im[y:y+h,x:x+w]
    part[:]=(fg+alpha*part+127)//255


def line(im,x0,y0,x1,y1,c=LINE,t=1):
    cv2.line(im,(x0,y0),(x1,y1),c,t,cv2.LINE_AA)


def aim(im,x,y,c=FG):
    for color,t in ((DARK,4),(c,2)):
        cv2.circle(im,(x,y),8,color,t,cv2.LINE_AA)
        for j in (-1,1):
            line(im,x+j*11,y,x+j*16,y,color,t)
            line(im,x,y+11*j,x,y+16*j,color,t)


def point_of_click(x,y):
    """Inverse of the two LEFT rectified views. Never interpret a raw or right-eye click as left Q6."""
    for x0,y0,w,h in (DEPTH,SMALL[2]):
        if x0<=x<x0+w and y0<=y<y0+h:
            return min(639,int((x-x0+.5)*640/w)),min(479,int((y-y0+.5)*480/h))
    return None


def here(rect,u,v):
    x,y,w,h=rect
    return x+int((u+.5)*w/640),y+int((v+.5)*h/480)


def colors(cam,index):
    # Monotone distance in mm for a verified camera. Diagnostic mode uses disparity in pixels.
    code=np.arange(1,6144,dtype="f")/64.
    if cam:
        denom=code-float(cam["d_cx"])
        z=float(cam["fx"]*cam["baseline_mm"])/np.maximum(denom,.00001)
        scale=np.log(3600./z)/np.log(12.)
        labels=["300","558","1039","1934","3600"]
    else:
        scale=np.sqrt(code/96.)
        labels=["96","54","24","6","0"]
    ramp=cv2.applyColorMap(np.arange(256,dtype="u1"),HUES[index][1])[:,0]
    lut=np.zeros((65536,3),dtype="u1")
    lut[1:6144]=ramp[np.rint(255*np.clip(scale,0,1)).astype("u1")]
    return lut,ramp,labels


def main_template():
    m=np.full((H,W,3),BG,"u1")
    m[22:62,32:39]=GREEN
    txt(m,56,22,"OmniStereo",34,FG,True)
    txt(m,292,34,"PG200   /   双目测量",19,SUB)
    line(m,32,84,1567,84)
    line(m,713,112,713,733)
    for i,(x,y,w,h) in enumerate(SMALL):
        txt(m,x,y-36,("左目原图","右目原图","左目校正","右目校正")[i],20,FG,True)
        txt(m,x+w,y-30,("RAW   L","RAW   R","RECT   L","RECT   R")[i],13,SUB,True,right=True)
        m[y:y+h,x:x+w]=DARK
    m[134:734,729:1529]=DARK
    m[758:934,32:1568]=CARD
    for x in (520,1019):line(m,x,777,x,914)
    for x,k in ((52,"点选读数"),(542,"障碍方位"),(1041,"包裹测量")):txt(m,x,777,k,18,SUB,True)
    txt(m,32,959,"单击深度图读数    C 调色    P 点云    U 前景点    O 位置复核    N 双目共视    B 拟合框    M 单帧    F 静态八帧    T 连续测量    E 棋盘误差    S 保存    Esc 退出",16,SUB)
    return m


def grid_status(im,note,color=YELLOW):
    txt(im,1150,959,note,16,color,False,418)


def raw_image(target,gray):
    small=cv2.resize(gray,(320,240),interpolation=cv2.INTER_AREA)
    cv2.cvtColor(small,cv2.COLOR_GRAY2BGR,dst=target)


def frame_label(im,f,fpga_fps,fps,source):
    if f is None:
        txt(im,1568,31,"等待有效双目帧",22,YELLOW,True,right=True)
        return
    txt(im,534,32,f"#{f['frame_id']}    640 × 480    D96  /  Q6",19,FG,True,381)
    txt(im,935,35,source,16,YELLOW if not f["calib_id"] or "仿真" in source else GREEN,True,236)
    speed=lambda x:f"{x:.2f}" if x else "—"
    txt(im,1568,33,f"采集 {speed(fpga_fps)}    接收 {speed(fps)} fps",19,GREEN,True,372,True)


def inspect(im,f,cam,uv):
    if uv is None:
        txt(im,52,826,"单击右侧图像",25)
        txt(im,52,887,"读取左目校正坐标对应的原始 Q6 样本",16,SUB)
        return
    p=at_pixel(f,*uv,cam)
    for r in (DEPTH,SMALL[2]):aim(im,*here(r,*uv))
    txt(im,493,778,f"u {uv[0]}   v {uv[1]}   ·   0x{p['conf']:02X}",16,BLUE,False,274,True)
    d=f"{p['d_px']:.4f} px" if "d_px" in p else "无视差"
    txt(im,52,820,d,26,FG,True,218)
    if "z_mm" in p:
        txt(im,262,820,f"Z {p['z_mm']:.1f} mm",25,GREEN,True,238)
        txt(im,52,880,f"X {p['x_mm']:.1f}     Y {p['y_mm']:.1f}     斜距 {p['range_mm']:.1f} mm",17,SUB,False,445)
    else:
        note={"invalid":"无效视差","untrusted":"低置信度或填充点","uncalibrated":"未绑定实测标定",
              "infinite":"无有限深度"}[p["reason"]]
        txt(im,52,878,note+"，不输出毫米读数",17,YELLOW)


def hazards(im,f,cam):
    s=f["certificate"]
    late=s["alert_ms"]>50
    status=s["global_alert"] if cam and not late else 3
    label,col=STATES[status]
    txt(im,995,778,f"{label}     深度至提交 {s['alert_ms']:.2f} ms",16,RED if late else col,True,300,True)
    for i,j in enumerate(s["sectors"]):
        xx=543+92*i
        name=("左","左前","中","右前","右")[i]
        c=STATES[j][1] if cam and not late and status!=3 else SUB
        im[849:855,xx:xx+84]=c
        txt(im,xx+(34 if len(name)==1 else 25),817,name,16,c,True)
    nearest=at_pixel(f,s["max_x"],s["max_y"],cam) if s["max_q"] else {}
    if "z_mm" in nearest:
        text=f"最近 Z {nearest['z_mm']:.1f} mm    ({s['max_x']}, {s['max_y']})"
    elif not cam:text="标定未生效，硬件预警已关闭"
    else:text="无可信距离"
    txt(im,543,881,text,17,FG if cam else SUB,False,452)


def refocus(reason):
    if reason in ("exposure_step","local_motion","global_motion","unobserved_depth"):
        return "画面有变化，请固定相机和箱体后再按 F"
    if reason in ("out_of_sync","frame_gap","burst_length"):
        return "双目同步或连续帧不足，请检查采集状态"
    if reason in ("no_registered_support","unreliable_desk","independent_support"):
        return "桌面参照不足，请让箱体周围露出更多纹理"
    if reason in ("support_sensitivity","joint_sensitivity","uncertainty","missing_precision"):
        return "尺寸对噪声过于敏感，请靠近或改变视角"
    if reason in ("unresolved_width","underresolved_width","thin_side_without_roof","unresolved_height"):
        return "薄边分辨率不足，请靠近并露出顶面"
    if reason in ("roof_support","raw_roof","raw_depth"):
        return "可信深度点不足，请改善照明并露出顶面"
    if reason in ("geometry","contour_disagreement","optical_fit_unavailable","no_isolated_component"):
        return "轮廓不完整，请露出四周边界并移开遮挡"
    return reason


def measurement(im,result,busy,auto,cal,simulation=False):
    tag=("连续  ·  " if auto else "")+("求解中" if busy else "仿真参数" if simulation and cal else "已标定" if cal else "等待标定")
    if result:
        tag=f"样本 #{result['last']}  /  {result['n']} 帧   "+("连续" if auto else "已冻结")
    txt(im,1547,779,tag,16,BLUE,True,360,True)
    if not result:
        txt(im,1041,826,("选择 M 或 F 开始测量" if cal else "当前仅显示视差") if not busy else "正在拟合箱体",23,FG,True)
        txt(im,1041,882,"长 × 宽 × 高  /  体积     仅使用可信硬件视差",16,SUB)
    elif "reason" in result:
        txt(im,1041,825,"拒测",24,YELLOW,True)
        txt(im,1041,882,refocus(result["reason"]),17,FG,False,500)
    else:
        s=" × ".join(f"{a:.1f}" for a in result["dimensions_mm"])
        txt(im,1041,815,s+" mm",23,FG,True,504)
        txt(im,1041,858,f"体积 {result['volume_cm3']:.1f} cm³    中心斜距 {result['range_mm']:.1f} mm",17,GREEN,True,504)
        xyz="   ".join(f"{a:.0f}" for a in result["xyz_mm"])
        txt(im,1041,897,f"中心 XYZ   {xyz} mm     求解 {result['solver_ms']:.0f} ms",15,SUB,False,507)


class Dashboard:
    def __init__(self,cam):
        self.cam=cam
        self.uv=None
        self.base=main_template()
        self.choose(0)

    def choose(self,index):
        self.index=index%len(HUES)
        self.lut,self.ramp,self.labels=colors(self.cam,self.index)

    def draw(self,f,hw=0.,fps=0.,note="",result=None,busy=False,auto=False,simulation=False,target=None):
        m=self.base.copy()
        live="标定 "+f"{f['calib_id']:08X}" if self.cam and f else "诊断网格  ·  无毫米值"
        frame_label(m,f,hw,fps,"离线 RTL 仿真" if simulation else live)
        grid_status(m,note)
        if f is None:
            txt(m,740,98,"FPGA 视差",20,FG,True)
            txt(m,864,357,"暂无有效视频",30,FG,True)
            txt(m,864,415,"请检查千兆网口、相机锁定和固件标定号",19,SUB)
            txt(m,52,841,"未连接",20,YELLOW)
            txt(m,542,841,"未知",20,YELLOW)
            txt(m,1041,841,"暂无读数",20,YELLOW)
            return m
        if bool(self.cam)!=bool(f["calib_id"]):raise ValueError("display_profile")
        c=f["certificate"]
        for rect,k in zip(SMALL,("raw_left","raw_right","left","right")):
            x,y,w,h=rect
            raw_image(m[y:y+h,x:x+w],f[k])
        txt(m,32,98,f"同步偏差 {c['skew_lines']:+.3f} 行    Δt {c['dt_cyc']:+d} 周期    27 MHz",15,BLUE,False,650)
        txt(m,740,98,"深度  /  mm" if self.cam else "视差  /  px",19,FG,True)
        txt(m,900,100,HUES[self.index][0],16,BLUE,True)
        txt(m,1567,100,f"无效 {100*c['invalid']/307200:.2f}%    计量剔除 {100*c['excluded']/307200:.2f}%",16,SUB,False,485,True)
        # Palette only. Do not blur or interpolate the left/right disparity boundary.
        q=f["disp_q"]
        tile=np.take(self.lut,q,axis=0,mode="clip")
        dim=np.where(reliable(q,f["conf"]),255,81).astype("u1")
        faded=cv2.multiply(tile,cv2.cvtColor(dim,cv2.COLOR_GRAY2BGR),scale=1/255.)
        x,y,w,h=DEPTH
        # Pixel-center inverse mapping is shared with point_of_click.
        cv2.resize(faded,(w,h),dst=m[y:y+h,x:x+w],interpolation=cv2.INTER_NEAREST_EXACT)
        m[y:y+h,1535:1546]=cv2.resize(self.ramp[::-1,None,:],(11,h),interpolation=cv2.INTER_NEAREST)
        for i,label in enumerate(self.labels):
            ty=y+12+i*(h-24)//4
            txt(m,1553,ty-7,label,13,FG,True)
        loc=target if self.cam and target and target.get("found") and target.get("frame_key")==sample_id(f) else None
        if loc:
            x0,y0,x1,y1=loc["box"]
            cv2.rectangle(m,here(SMALL[2],x0,y0),here(SMALL[2],x1,y1),GREEN,2,cv2.LINE_AA)
            aim(m,*here(SMALL[2],loc["u"],loc["v"]),GREEN)
            coord="  ".join(f"{v:.1f}" for v in loc["xyz_mm"])
            txt(m,32,413,f"可见面 ({loc['u']:.1f}, {loc['v']:.1f})    XYZ {coord} mm    主机 {loc['ms']:.1f} ms",16,GREEN,True,654)
        else:
            txt(m,32,413,f"采集至 CCL {c['location_ms']:.2f} ms     "+("未检出可信目标" if self.cam else "诊断模式，坐标关闭"),15,BLUE,False,654)
        inspect(m,f,self.cam,self.uv)
        hazards(m,f,self.cam)
        measurement(m,result,busy,auto,self.cam,simulation)
        return m


def rotation(yaw,pitch):
    c,s=math.cos(yaw),math.sin(yaw)
    a,b=math.cos(pitch),math.sin(pitch)
    return np.array([[c,0,s],[b*s,a,-b*c],[-a*s,b,a*c]],dtype="f")


def zbuf(width,height,x,y,z):
    """Nearest visible sample in camera coordinates at each occupied screen pixel."""
    ids=np.flatnonzero((x>=0)&(x<width)&(y>=0)&(y<height))
    flat=y[ids]*width+x[ids]
    # A fitted pivot promotes the view to float64. Rounding minima to float32
    # before an exact winner comparison can silently discard every measured point.
    nearest=np.full(width*height,np.inf,dtype=np.result_type(z.dtype,np.float32))
    np.minimum.at(nearest,flat,z[ids])
    return ids[nearest[flat]==z[ids]]


def height_colors(points,model,ramp,lit):
    """Display signed height relative to the fitted base. Never move, insert or discard a point."""
    vertices=np.asarray(model["corners_xyz_mm"],dtype="f")
    rows=vertices[[4,2,1]]-vertices[0]
    lengths=np.linalg.norm(rows,axis=1)
    local=(points-vertices[0])@(rows/lengths[:,None]).T
    height=local[:,2]/lengths[2]
    # Lower the brightness away from the fitted object. All surrounding measurements remain visible.
    outside=np.maximum(0.,np.maximum(-local,local-lengths)).max(axis=1)
    fade=np.exp(-outside/max(2.,.10*float(min(lengths))))
    weight=(np.clip(height*6,0.,1.)*fade)[:,None]
    index=np.rint(26.+184.*np.clip(height,0.,1.)).astype("i")
    tint=ramp[index].astype("f")*lit[:,None]*.84+37.
    context=lit[:,None]*np.array([93.,76.,61.],dtype="f")
    return np.rint(context+weight*(tint-context)).astype("u1")


class PointView:
    def __init__(self):
        from panel_preview_v9 import PanelTask
        from visible_span_v9 import Caliper
        self.caliper=Caliper()
        self.panel=PanelTask()
        self.drag=None
        self.reset()

    def reset(self):
        self.panel.clear()
        self.caliper.clear()
        self.pivot=None
        self.surface_only=False
        self.observation_mode=0
        self.observation_layers=None
        self.surface_cache=None
        self.cloud_cache=None
        self.yaw=-.26
        self.pitch=.16
        self.zoom=1.
        self.drag=None

    def turn(self,dx,dy):
        self.yaw=(self.yaw+dx+math.pi)%(math.pi*2)-math.pi
        self.pitch=max(-1.5,min(1.5,self.pitch+dy))

    def magnify(self,factor):
        self.zoom=min(8.,max(.25,self.zoom*factor))

    def focus(self,model,cam):
        self.reset()
        self.pitch=.47
        self.pivot=np.array(model["xyz_mm"],float)
        span=np.linalg.norm(model["dimensions_mm"])
        self.magnify(460*max(100,self.pivot[2])/(1.14*float(cam["fx"])*span))

    def focus_samples(self,samples,cam):
        self.reset()
        xyz=samples["xyz"].astype(float)
        self.pivot=np.median(xyz,axis=0)
        lo,hi=np.percentile(xyz,[1,99],axis=0)
        span=max(1.,float(np.linalg.norm(hi-lo)))
        self.magnify(460*max(100,self.pivot[2])/(1.14*float(cam["fx"])*span))

    def switch_observations(self,frame,region,cam):
        from observation_layers_v9 import inspect
        self.caliper.clear()
        self.panel.clear()
        if self.observation_mode>=3:self.observation_mode=0
        previous=self.observation_layers
        if previous is None or previous.frame is not frame or previous.region is not region:
            self.observation_layers=inspect(frame,region,cam)
            self.observation_mode=0
        mode=(self.observation_mode+1)%3
        self.observation_layers.select(frame,region,cam,mode)
        self.observation_mode=mode

    def toggle_panel(self,pool,frozen,lock,mode=3):
        self.caliper.clear()
        if self.observation_mode==mode or (self.panel.pending is not None and self.panel.mode==mode):
            self.panel.clear()
            self.observation_mode=0
            return "已返回原始前景筛选"
        if not frozen or frozen[1] is not None or not lock:return "请先用 U 冻结当前目标"
        if self.observation_mode>=3:self.observation_mode=0
        self.panel.request(pool,frozen[0],frozen[2],lock,mode)
        if mode==4:return "正在复核可见面中心，按 O 取消"
        return "正在核对左右眼可见面，按 N 取消"

    def poll_panel(self,frozen,lock):
        ok=self.panel.poll(frozen,lock)
        if ok is None:return None
        if self.panel.mode==4:
            if not ok:return "当前帧不适用面积加权，保留实时坐标"
            self.observation_mode=4
            return "位置复核只用于冻结帧，按 O 返回"
        if not ok:return "双目共视证据不足，保留当前点层"
        self.observation_mode=3
        return "双目共视仅供观察，按 N 返回原筛选"

    def mouse(self,ev,x,y,flags,_):
        if ev==cv2.EVENT_RBUTTONDOWN:self.caliper.pick(x,y)
        if ev==cv2.EVENT_LBUTTONDOWN:self.drag=x,y
        if ev==cv2.EVENT_LBUTTONUP:self.drag=None
        if ev==cv2.EVENT_LBUTTONDBLCLK:self.reset()
        if ev==cv2.EVENT_MOUSEWHEEL:self.magnify(1.12 if flags>0 else 1/1.12)
        if ev==cv2.EVENT_MOUSEMOVE and self.drag:
            if not flags&cv2.EVENT_FLAG_LBUTTON:self.drag=None
            else:
                self.turn((x-self.drag[0])*.006,(y-self.drag[1])*.006)
                self.drag=x,y

    def draw(self,frame,dash,step=2,simulation=False,model=None,observed=None):
        if observed is not None and model is not None:raise ValueError("mixed_surface_and_box")
        if model is not None and not bound_model(frame,model):raise ValueError("fit_frame_identity")
        span=self.caliper.layer(frame,observed,dash.cam,self.observation_mode)
        m=np.full((CLOUD_H,CLOUD_W,3),BG,"u1")
        title="冻结前景" if observed else "冻结拟合" if model else "三维点云"
        txt(m,32,26,title,26,YELLOW if model or observed else FG,True)
        txt(m,183,34,"PG200   /   左目相机坐标系   /   mm",17,SUB)
        line(m,32,76,1247,76)
        line(m,32,715,1247,715)
        mode=("H 全景" if self.surface_only else "H 可见面")+"    V 保存测量    B 实时点云" if model else "G 聚焦选点    U 前景点    B 冻结拟合"
        if observed:mode="H 切换点层    V 仅存原筛选与原帧    U 实时"
        if observed and self.observation_mode==3:mode="N 原筛选    H 切换点层    V 仅存原筛选与原帧    U 实时"
        if observed and self.observation_mode==4:mode="O 原筛选    H 切换点层    V 仅存原筛选与原帧    U 实时"
        if span:mode="右键选 A、B    第三次重选    V 存原帧    Y 返回"
        txt(m,32,743,"拖动旋转    滚轮缩放    A / D 转向    "+mode+"    R 复位    P 返回",17,SUB)
        if frame is None or not dash.cam:
            self.reset()
            txt(m,342,340,"等待新鲜、带实测标定的 FPGA 深度帧",29,FG,True)
            txt(m,342,394,"视差无物理尺度时不生成三维点云",20,YELLOW)
            return m
        weak=second=None
        if observed is not None:
            v=observed.check(frame,dash.cam)
            if self.observation_mode==4:
                second=self.panel.preview.select(frame,observed,dash.cam)
            elif self.observation_mode==3:
                v=self.panel.preview.select(frame,observed,dash.cam)
            elif self.observation_mode:
                v,weak=self.observation_layers.select(frame,observed,dash.cam,self.observation_mode)
            xyz,gray,q=v["xyz"],v["gray"],v["q"]
            step=1
        elif model and self.surface_only:
            from contest_mesh_v9 import visible
            prev=self.surface_cache
            if not prev or prev[0] is not frame or prev[1] is not model or prev[2]!=dash.cam:
                v,_,_=visible(frame,model,dash.cam)
                self.surface_cache=(frame,model,dict(dash.cam),v)
            v=self.surface_cache[3]
            xyz,gray,q=v["xyz"],v["gray"],v["q"]
            step=1
        elif model:
            # Cache only the exact frozen immutable input during a camera orbit.
            prev=self.cloud_cache
            if not prev or prev[0] is not frame or prev[1] is not model or prev[2]!=dash.cam or prev[3]!=step:
                self.cloud_cache=(frame,model,dict(dash.cam),step,measured_points(frame,dash.cam,step))
            xyz,gray,q=self.cloud_cache[4]
        else:
            self.surface_cache=self.cloud_cache=None
            xyz,gray,q=measured_points(frame,dash.cam,step)
        tag=("离线测试  " if simulation else "")+f"#{frame['frame_id']}"
        if model:tag+=f"    {model['n']} 帧拟合  /  "+("可见面支持点" if self.surface_only else "末帧点云")
        if observed:
            if self.observation_mode==4:tag+="    可见面位置复核"
            elif self.observation_mode==3:tag+="    双目共视  /  辅助显示"
            else:tag+="    "+("原筛选","含弱纹理","局部平面一致")[self.observation_mode]+"  /  未拟合"
        txt(m,1248,31,f"{tag}      {len(q):,} 点     采样间隔 {step} px",19,YELLOW if model or observed else GREEN,True,711,True)
        if not len(q):
            self.caliper.clear()
            if not model and not observed:self.pivot=None
            msg="未找到可独立支持的表面点" if model and self.surface_only else "无可信三维点"
            if observed:msg="本层没有支持点，按 H 切换"
            txt(m,406,361,msg,25,YELLOW)
            return m
        if self.pivot is None:
            self.pivot=np.median(xyz,axis=0)
        mat=rotation(self.yaw,self.pitch)
        px_per_mm=self.zoom*float(dash.cam["fx"])*1.14/max(100,float(self.pivot[2]))
        # Orthographic orbit. Keep the pivot still until reset, no temporal filling.
        view=(xyz-self.pivot)@mat.T
        xx=np.rint(616+px_per_mm*view[:,0]).astype("i")
        yy=np.rint(319+px_per_mm*view[:,1]).astype("i")
        canvas=m[77:715,24:1256]
        ids=zbuf(1232,638,xx,yy,view[:,2])
        lit=.65+.35*(gray[ids].astype("f")/255.)
        if model:paint=height_colors(xyz[ids],model,dash.ramp,lit)
        else:
            col=dash.lut[q[ids]].astype("f")
            paint=(col*.79*lit[:,None]+np.float32(52)).astype("u1")
            if weak is not None:
                # Use a dedicated two-tone palette to avoid confusion with the depth ramp.
                paint[:]=BLUE
                paint[weak[ids]]=YELLOW
        # A point sprite is two display pixels across, never a new metric sample.
        # The closest point wins even when the sprite footprints overlap.
        x,y,depth=xx[ids],yy[ids],view[ids,2]
        z=np.full((639,1233),np.inf,dtype=np.result_type(depth.dtype,np.float32))
        z[y,x]=depth
        canvas[y,x]=paint
        if span:
            sprite=np.full((638,1232),-1,dtype="i")
            sprite[y,x]=ids
        for mx,my in ((1,0),(0,1),(1,1)):
            xx1=x+mx
            yy1=y+my
            update=(xx1<1232)&(yy1<638)&(depth<z[yy1,xx1])
            ux,uy=xx1[update],yy1[update]
            z[uy,ux]=depth[update]
            canvas[uy,ux]=paint[update]
            if span:sprite[uy,ux]=ids[update]
        if model:
            # Outline only. Binary vertex order from silhouette_v71, Z bit is height.
            v=(np.asarray(model["corners_xyz_mm"])-self.pivot)@mat.T
            pts=np.rint([616,319]+px_per_mm*v[:,:2]).astype("i")
            for i in range(8):
                for bit in (1,2,4):
                    if i&bit:continue
                    x0,y0=pts[i]
                    x1,y1=pts[i|bit]
                    line(canvas,x0,y0,x1,y1,DARK,4)
                    line(canvas,x0,y0,x1,y1,YELLOW if bit==1 else FG,2)
            label=" × ".join(f"{v:.1f}" for v in model["dimensions_mm"])
            cv2.rectangle(canvas,(14,12),(506,55),DARK,-1)
            txt(canvas,26,22,f"拟合轮廓    {label} mm",18,YELLOW,True,474)
            cv2.rectangle(canvas,(884,12),(1217,55),DARK,-1)
            txt(canvas,899,25,"离底高度",15,SUB,True)
            txt(canvas,989,25,"0",15,FG,True,right=True)
            canvas[26:40,1004:1101]=dash.ramp[np.rint(np.linspace(26,210,97)).astype("i")]
            txt(canvas,1116,25,f"{model['dimensions_mm'][2]:.1f} mm",15,FG,True,96)
        elif observed is not None:
            if span:self.draw_span(canvas,sprite,v,xx,yy)
            elif second is not None:
                here=np.asarray([observed.location["xyz_mm"],second["xyz_mm"]])
                projected=(here-self.pivot)@mat.T
                marks=np.rint([616,319]+px_per_mm*projected[:,:2]).astype("i")
                cv2.rectangle(canvas,(14,12),(607,106),DARK,-1)
                for j,(label,color) in enumerate((("原始定位",BLUE),("面积加权",YELLOW))):
                    xx,yy=map(int,marks[j])
                    if 0<=xx<1232 and 0<=yy<638:
                        if j:aim(canvas,xx,yy,color)
                        else:
                            cv2.circle(canvas,(xx,yy),12,DARK,5,cv2.LINE_AA)
                            cv2.circle(canvas,(xx,yy),12,color,2,cv2.LINE_AA)
                    x0,y0,z0=here[j]
                    txt(canvas,26,20+29*j,label,17,color,True)
                    txt(canvas,131,20+29*j,f"X {x0:+.1f}     Y {y0:+.1f}     Z {z0:.1f} mm",17,color,True,456)
                txt(canvas,26,79,"冻结帧可见面中心    不代表箱体几何中心",15,SUB)
                cv2.rectangle(canvas,(903,12),(1216,78),DARK,-1)
                txt(canvas,917,20,f"复核像素    ({second['u']:.1f}, {second['v']:.1f})",16,FG,True,280)
                txt(canvas,917,49,f"实测支持    {second['matched']:,} 点",16,SUB,True,280)
            elif weak is not None:
                cv2.rectangle(canvas,(14,12),(802,55),DARK,-1)
                n=int(weak.sum())
                txt(canvas,26,22,f"蓝色  原筛选  {len(q)-n:,}",18,BLUE,True,222)
                txt(canvas,262,22,f"黄色  弱纹理  +{n:,}",18,YELLOW,True,227)
                txt(canvas,504,22,"仅供查看    不参与尺寸或体积",18,FG,True,284)
            else:
                cv2.rectangle(canvas,(14,12),(630,55),DARK,-1)
                which="局部一致的原始视差子集" if self.observation_mode==2 else "仅显示原始视差支持点"
                if self.observation_mode==3:
                    txt(canvas,26,22,"双目共视假设下的原始点    不用于尺寸或体积验收",18,YELLOW,True,580)
                else:txt(canvas,26,22,which+"    未计算尺寸或体积",18,YELLOW,True,580)
        elif dash.uv is not None:
            p=at_pixel(frame,*dash.uv,dash.cam)
            if "z_mm" in p:
                vx,vy,_=mat@(np.array([p["x_mm"],p["y_mm"],p["z_mm"]])-self.pivot)
                aim(canvas,round(616+px_per_mm*vx),round(319+px_per_mm*vy))
        # Axis triad and true orthographic scale. No invented points or mesh faces.
        for i,c in enumerate((RED,GREEN,BLUE)):
            v=mat[:,i]
            dx,dy=int(46*v[0]),int(46*v[1])
            cv2.arrowedLine(m,(106,624),(106+dx,624+dy),c,2,cv2.LINE_AA,tipLength=.21)
            txt(m,100+int(1.47*dx),617+int(1.47*dy),"XYZ"[i],15,c,True)
        length=max(1,round(120/px_per_mm))
        n=10**math.floor(math.log10(length))
        length=max(n,round(length/n)*n)
        length_px=round(length*px_per_mm)
        line(m,1226-length_px,658,1226,658,FG,2)
        for x in (1226-length_px,1226):line(m,x,652,x,664,FG,2)
        txt(m,1226,672,f"{length} mm",15,FG,True,right=True)
        txt(m,1248,744,f"正交视图    {math.degrees(self.yaw):+.0f}°  /  {math.degrees(self.pitch):+.0f}°      {self.zoom:.2f}×",16,BLUE,True,right=True)
        return m

    def draw_span(self,canvas,sprite,points,xx,yy):
        tool=self.caliper
        marks=[(int(xx[i]),int(yy[i])) for i in tool.indices]
        if len(marks)==2:
            for c,w in ((DARK,5),(FG,2)):cv2.line(canvas,*marks,c,w,cv2.LINE_AA)
        for j,(x,y) in enumerate(marks):
            c=(GREEN,YELLOW)[j]
            if 0<=x<1232 and 0<=y<638:
                cv2.circle(canvas,(x,y),9,DARK,5,cv2.LINE_AA)
                cv2.circle(canvas,(x,y),9,c,2,cv2.LINE_AA)
                cv2.circle(canvas,(x,y),2,c,-1)
                sx,sy=min(x+13,1194),max(6,min(599,y-30))
                cv2.rectangle(canvas,(sx-3,sy-2),(sx+22,sy+24),DARK,-1)
                txt(canvas,sx,sy,"AB"[j],16,c,True)
                sprite[sy-2:sy+25,sx-3:sx+23]=-2
        # The UI has no depth samples. Exclude its footprint from picking.
        sprite[12:150,14:388]=-2
        sprite[12:144,828:1217]=-2
        sprite[454:637,0:174]=-2
        sprite[565:637,985:1232]=-2
        cv2.rectangle(canvas,(14,12),(387,149),DARK,-1)
        cv2.rectangle(canvas,(828,12),(1216,143),DARK,-1)
        txt(canvas,29,21,"实测点  /  左图像素与原始 Q6 码",17,SUB,True)
        for j,name in enumerate(("A","B")):
            s="右键选点" if j==len(marks) else "等待"
            if j<len(marks):
                row=points[tool.indices[j]]
                s=f"({row['u']}, {row['v']})      {row['q']} 码"
            txt(canvas,29,54+j*30,name+"      "+s,18,(GREEN,YELLOW)[j],True,340)
        txt(canvas,29,118,tool.message or "手动量距，不作为箱体尺寸",15,YELLOW if tool.message else SUB,False,340)
        record=tool.result
        txt(canvas,845,21,"两点直线距离  /  mm",17,SUB,True)
        if record:
            txt(canvas,845,44,f"{record['direct_mm']:.2f}",32,FG,True,350)
            txt(canvas,845,89,"XYZ 差     "+"   ".join(f"{a:+.1f}" for a in record["delta_mm"]),16,BLUE,True,350)
            shift=record["change_one_code_mm"]
            note="超出码域" if shift is None else f"最大变化 {shift:.2f} mm"
            txt(canvas,845,116,"Q6 ±1 码     "+note,15,SUB,False,350)
        else:
            txt(canvas,845,59,"请选择同帧两个不同的表面点",19,FG,True)
            txt(canvas,845,102,"端点深度由原始视差和标定决定",16,SUB)
        tool.show(sprite)
