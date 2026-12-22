"""26 existing fit poses. Do not open withheld poses or any object labels."""
from pathlib import Path
from dev_pixels import ROOT,RESULTS,np,cv2,sha,stamp,require,get,store
from geometry_v11.quality import optical_range as calc

PATH = ROOT/"board_test_kit/results_v10/ipad_20261221_232017_174169"
DIGEST = "5362d60a841cd2634ab592927bb4df616387697732d25e995c214cc5058dcf01"
VARIANTS = {"installed_family":{}, "square":dict(square=True),
            "extra_radial":dict(radial3=True), "radial_only":dict(square=True,radial3=True,symmetric=True)}
COLUMNS = ["span_x_pct","span_y_pct","mean_delta_x","mean_delta_y","mae_delta_x","mae_delta_y"]
X = [120,220,320,420,520]
Y = [60,140,220,300,380,440]
PIXELS = np.stack(np.meshgrid(X,Y),axis=-1).reshape(-1,2)


def load():
    path = PATH/"fit.json"
    require(sha(path)==DIGEST,"wrong lens model or pitch")
    fit = get(path)
    ids = fit["fit_ids"]
    require(len(set(ids))==len(ids)==26 and fit["train"]==26,"pose protocol")
    poses = []
    for n in ids:
        name = PATH/f"pose_{n:03d}.json"
        require(sha(name)==fit["receipts"][name.name],"corner receipt")
        data = get(name)
        require(data["index"]==n and data["split"]=="fit","not a fit pose")
        poses.append([data["L"],data["R"]])
    samples = np.asarray(poses,float)
    require(samples.shape==(26,2,54,2) and np.isfinite(samples).all(),"incomplete pose")
    board = np.zeros((54,3),'f')
    board[:,:2] = np.mgrid[:9,:6].T.reshape(-1,2)*fit["square_mm"]
    return fit,samples,board


def run():
    cv2.setNumThreads(1)
    fit,samples,board = load()
    profile = {k.relative_to(ROOT).as_posix():sha(k) for k in [Path(__file__),Path(calc.__file__)]}
    area = [cv2.contourArea(cv2.convexHull(x.astype("f").reshape(-1,2)))/(640.*480.)
            for x in samples.transpose(1,0,2,3)]
    results = dict(fit=DIGEST,OPENCV=cv2.__version__,source=profile,
                   max_xy=samples.max((0,2)).tolist(),min_xy=samples.min((0,2)).tolist(),
                   span_hull_fraction=area,tests={},X=X,Y=Y,pose_count=len(samples),
                   stored_images=False,changes_board=False,uses_sizes=False,
                   split="in original fit order, index modulo five",columns=COLUMNS)
    print("raw limits",results["min_xy"],results["max_xy"],area,flush=True)
    for name,kw in VARIANTS.items():
        models=[]
        values=np.zeros((len(samples),len(COLUMNS)))
        for i in range(5):
            mask=np.arange(len(samples))%5==i
            m = calc.Pair.fit(samples[~mask],board,**kw)
            values[mask]=m.check(samples[mask],board,fit["square_mm"])
            models.append(m)
        item=dict(mad=abs(values).mean(0).tolist(),per_pose=values.tolist(),
                  rms=[m.rms for m in models],sensitivity={})
        print(name, np.round(item["mad"],4),flush=True)
        for mm in (500,1000,2000,3000):
            delta,valid=calc.sensitivity(fit,models,PIXELS,mm)
            require(valid.all(),"test region out of bounds")
            std=delta.std(0,ddof=1).reshape(len(Y),len(X))
            spread=np.ptp(delta,axis=0).reshape(std.shape)
            record=dict(std_pct=std.tolist(),avg_pct=delta.mean(0).reshape(std.shape).tolist(),
                        spread_pct=spread.tolist(),median_sd=np.median(std,axis=1).tolist(),
                        worst_spread=np.max(spread,axis=1).tolist())
            item["sensitivity"][str(mm)]=record
        results["tests"][name]=item
        print("3m s.d. by row",np.round(item["sensitivity"]["3000"]["median_sd"],2),flush=True)
    require(np.isfinite(values).all() and load()[0]==fit,"changed observations")
    path = RESULTS/("camera_envelope_"+stamp()+".json")
    print(path.name, store(path, results))


if __name__=="__main__":
    run()
