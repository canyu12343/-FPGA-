"""Independent vertical-only diagnostic for the OSC9/OSV8 raw images.

The descriptor and registration steps are sparse. The only reported optical
displacements are y_left - y_right. No table, calibration or Q6 input, no
metric output and no changes to the images fed to the FPGA.
"""
from check_axes_live import Path,ROOT,np,cv2,sys,json,time,hashlib,Frames,SOURCE,PORT,W,H,socket

def quantile(values):
    return [round(float(v),5) for v in np.quantile(values,[.1,.5,.9])]

def align(left,right):
    if any(x.shape!=(H,W) or x.dtype!=np.uint8 for x in (left,right)):
        raise ValueError("raster")
    a,b=np.ascontiguousarray(left),np.ascontiguousarray(right)
    alg=cv2.SIFT_create(nfeatures=550,contrastThreshold=.03)
    (u,da),(v,db)=[alg.detectAndCompute(k,None) for k in (a,b)]
    m=dict(features=[len(u),len(v)],usable=False)
    if min(m["features"])<24:return dict(m,reason="texture")
    matcher=cv2.BFMatcher(cv2.NORM_L2)
    def pairs(x,y):
        return {i.queryIdx:i.trainIdx for i,j in matcher.knnMatch(x,y,k=2) if i.distance<.72*j.distance}
    uv,vu=pairs(da,db),pairs(db,da)
    # A single keypoint can yield several orientations. Count it only once.
    ids=set()
    pts=[]
    for i,j in uv.items():
        if vu.get(j)!=i:continue
        cell=tuple(round(f) for f in (*u[i].pt,*v[j].pt))
        if cell not in ids:
            ids.add(cell)
            pts.append((u[i].pt,v[j].pt))
    m["mutual"]=len(pts)
    if len(pts)<24:return dict(m,reason="few_distinct_points")
    p,q=[np.ascontiguousarray(z) for z in np.array(pts,dtype='f').transpose(1,0,2)]
    raw=p[:,1]-q[:,1]
    m['raw_dy']=quantile(raw)
    def track(a,b,x,target):
        return cv2.calcOpticalFlowPyrLK(a,b,x,target.copy(),winSize=(13,13),maxLevel=0,
                   criteria=(cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,24,.002),
                   flags=cv2.OPTFLOW_USE_INITIAL_FLOW,minEigThreshold=1.e-4)
    r,s,_=track(a,b,p,q)
    back,t,_=track(b,a,r,p)
    # Screen only for registration quality and borders, never for small dy.
    keep=(s.ravel()>0)&(t.ravel()>0)&(np.linalg.norm(back-p,axis=1)<.45)
    for pt in (p,q,r):
        keep&=((pt>=9)&(pt<np.array([W-9,H-9]))).all(axis=1)
    x=p[keep]
    y=r[keep]
    dy=x[:,1]-y[:,1]
    m['kept']=len(dy)
    if len(dy)<24:return dict(m,reason="few_reversible_points")
    tiles=(x[:,1]//(H/3)).astype('i')*4+(x[:,0]//(W/4)).astype('i')
    medians=[np.median(dy[tiles==j]) for j in set(tiles) if np.sum(tiles==j)>=3]
    m['cells_with_three']=len(medians)
    if len(medians)<4:return dict(m,reason="concentrated_points")
    m.update(usable=True,dy=quantile(dy),abs_dy=quantile(abs(dy)),cell_medians=quantile(medians),
             within_one=float(np.mean(abs(dy)<=1.)),mad=float(np.median(abs(dy-np.median(dy)))))
    return m

def selftest():
    rand=np.random.default_rng(1705)
    left=cv2.GaussianBlur(rand.integers(0,256,(H,W),dtype="u1"),(5,5),1.4)
    empty=np.zeros_like(left)
    if align(empty,empty)['usable']:raise ValueError("flat")
    for dy in [-5.25,-1.5,-.35,0.,.45,1.5,17.2]:
        right=cv2.warpAffine(left,np.float32([[1.,0.,-16.25],[0.,1.,-dy]]),(W,H),flags=cv2.INTER_CUBIC)
        row=align(left,right)
        if not row['usable'] or abs(row['dy'][1]-dy)>.12:raise ValueError(str(row))
        print(dy,row['dy'][1])
    print("PASS signed optical offsets, blank rejected")

def save(rows,folder,mode,extra):
    ok=[m for m in rows if m["usable"]]
    med={k:np.median([r[k] for r in ok],axis=0).tolist() for k in
         ("mutual","kept","cells_with_three","raw_dy","dy","abs_dy","cell_medians","within_one","mad")} if ok else {}
    out=dict(mode=mode,vertical_only=True,metric=False,calibration_approved=False,observations=len(rows),
             usable=len(ok),median_of_sample_quantiles=med,samples=rows,stats=extra,opencv=cv2.__version__,
             script=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    with (folder/"summary.json").open("x") as f:json.dump(out,f,indent=2,allow_nan=False)
    print(len(rows),len(ok),med,flush=True)

def run(folder,seconds):
    if folder.parent.parent!=ROOT/'board_test_kit/results_v10' or not folder.parent.name.startswith('wired_') or not 12<=seconds<=90:
        raise ValueError("scope")
    folder.mkdir()
    rows=[]
    decoder=Frames()
    next_sample=0
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.bind(("",PORT))
        s.settimeout(.1)
        start=time.perf_counter()
        while time.perf_counter()-start<seconds:
            try:data,source=s.recvfrom(2048)
            except socket.timeout:continue
            if source!=(SOURCE,PORT):continue
            frame=decoder.push(data)
            if frame is None:continue
            elapsed=time.perf_counter()-start
            if elapsed<next_sample:continue
            next_sample=2*(int(elapsed//2)+1)
            seq,raw=frame
            pair=np.frombuffer(raw,'u1').reshape(H,W,2)
            m=align(pair[:,:,0],pair[:,:,1])
            m.update(frame_id=seq,elapsed=elapsed)
            rows.append(m)
            print(seq,m.get('dy'),m.get('reason'),flush=True)
    save(rows,folder,"OSV8 unrectified live",decoder.counts)

if __name__=="__main__":
    if sys.argv[1:]==["--test"]:selftest()
    else:run(Path(sys.argv[1]).resolve(),int(sys.argv[2]))
