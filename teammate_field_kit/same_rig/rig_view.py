"""Quick inspection on static texture. No new calibration, images or depth maps."""
import cv2
import numpy as np
import time

def check(left,right,ref,checker=False):
    if any(q.shape!=(480,640) or q.dtype!=np.uint8 for q in [left,right]):
        raise ValueError("需要 640×480 灰度原图")
    def warp(p,j):
        k,d,r,proj=[np.array(ref[x+j],float) for x in "KDRP"]
        return cv2.undistortPoints(p.reshape(-1,1,2).astype(float),k,d,R=r,P=proj).reshape(-1,2)
    info=dict(method="checker" if checker else "texture",status="INSUFFICIENT",matches=0)
    if checker:
        pairs=[]
        for im in (left,right):
            ok,q=cv2.findChessboardCornersSB(im,(9,6),flags=cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_ACCURACY)
            if not ok:return info
            q=q.reshape(6,9,2)
            if q[0,-1,0]<q[0,0,0]:q=q[::-1,::-1]
            if q[-1,0,1]<=q[0,0,1]:return info
            pairs.append(q.reshape(54,2))
        a,b=pairs
    else:
        # Use appearance-only matching in the original images. Never discard
        # a match according to its y error before reporting epipolar error.
        alg=cv2.SIFT_create(nfeatures=1400,contrastThreshold=.025)
        x,f=alg.detectAndCompute(left,None)
        y,g=alg.detectAndCompute(right,None)
        if min(len(x),len(y))<3:return info
        bf=cv2.BFMatcher(cv2.NORM_L2)
        def good(p,q):
            hits=bf.knnMatch(p,q,k=2)
            return {m.queryIdx:m.trainIdx for m,n in hits if m.distance<.72*n.distance}
        m=good(f,g);n=good(g,f)
        pairs=[(x[i].pt,y[j].pt) for i,j in m.items() if n.get(j)==i]
        if not pairs:return info
        a,b=np.array(pairs,float).transpose(1,0,2)
    span=np.ptp(a,axis=0)
    info.update(matches=len(a),span_px=span.tolist())
    if not checker and (len(a)<24 or span[0]<110 or span[1]<75):return info
    l=warp(a,"1");r=warp(b,"2")
    d=l[:,0]-r[:,0];dy=abs(l[:,1]-r[:,1])
    if not np.isfinite([d,dy]).all():raise ValueError("无效校正坐标")
    positive=float((d>0).mean())
    med,high=np.percentile(dy,[50,95])
    if positive<.85:status="EYE_ORDER"
    elif (checker and high<=.50) or (not checker and med<=.55 and high<=2.):status="OK"
    else:status="REVIEW"
    info.update(status=status,positive_fraction=positive,dy_median_px=float(med),dy_p95_px=float(high))
    return info

def summary(r):
    if not r:return "Press SPACE on a static textured scene or C for a 9x6 board"
    label=r['status']+" / "+r['method']+" / "+str(r['matches'])+" pairs"
    if "dy_p95_px" in r:label+=f" / dy median {r['dy_median_px']:.2f}  P95 {r['dy_p95_px']:.2f} px"
    return label

def preview(ref):
    from osv8_source import grab
    print("左右实况预览。用有字纸盒，放稳后按空格检查。可选 C 检查棋盘。Q 退出。")
    print("用手短暂遮住左镜头，应只有左画面变暗。确认字迹正向，再移开手。")
    print("检查只保留数值，未检测会显示 INSUFFICIENT。不要用空白桌面做特征快检。")
    name="PG200  |  Same stereo pair  |  OSV8 RAW 640x480"
    cv2.namedWindow(name,cv2.WINDOW_NORMAL)
    cv2.resizeWindow(name,1152,482)
    reports=[]
    result=None
    last=time.monotonic()
    try:
        while True:
            try:pair=grab(1,1.,False)[0]
            except ValueError as err:
                if time.monotonic()-last>=6:
                    raise ValueError("没有连贯的 OSV8 数据，请检查网线、52008、固件、软按键和端口占用。"+str(err))
                cv2.imshow(name,np.zeros((536,1280,3),np.uint8))
                if cv2.waitKey(20)&255 in (27,ord('q'),ord('Q')):break
                continue
            last=time.monotonic()
            l,r=pair["cam1"],pair["cam2"]
            both=cv2.cvtColor(np.hstack((l,r)),cv2.COLOR_GRAY2BGR)
            for text,x in (("LEFT / CAM1",14),("RIGHT / CAM2",654)):
                cv2.putText(both,text,(x,29),cv2.FONT_HERSHEY_SIMPLEX,.7,(64,235,205),2,cv2.LINE_AA)
            pad=np.zeros((56,1280,3),np.uint8)
            color=(70,230,190) if result and result["status"]=="OK" else (65,182,255)
            cv2.putText(pad,summary(result),(13,23),cv2.FONT_HERSHEY_SIMPLEX,.58,color,1,cv2.LINE_AA)
            cv2.putText(pad,f"Live #{pair['frame_id']}    SPACE texture    C checker    Q exit    Last check stays until next key",
                        (13,46),cv2.FONT_HERSHEY_SIMPLEX,.47,(200,205,220),1,cv2.LINE_AA)
            cv2.imshow(name,np.vstack((both,pad)))
            key=cv2.waitKey(12)&255
            if key in (27,ord("q"),ord("Q")) or cv2.getWindowProperty(name,cv2.WND_PROP_VISIBLE)<1:break
            if key in (32,ord('c'),ord('C')):
                result=check(l,r,ref,key!=32)
                result.update(frame_id=pair["frame_id"])
                reports.append(result)
                print(summary(result),flush=True)
    finally:cv2.destroyAllWindows()
    return reports
