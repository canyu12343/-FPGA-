"""Independent optimistic geometry for optical_meter's four roof edges.
Only use projected TRAIN labels inside this scorer. No images, no estimation.
"""
from ideal_edges import (ROOT,OUT,sha,plans,require,encode,TRAIN,TRAIN_SHA,poses,math,argparse,
                         Path,np,cv2,parallax,project_jacobian,VERTICES)
import json
from optical_meter_v9 import TOP,panels

TARGET=OUT.parent/"ideal_top_train_v9.json"
TWO="37ff2cb52ef526ea9413c3dc8abdfcfeea13064c26727c0a15acbb167ea2cd5e"


def check(m):
    fx,fy,cx,cy,B,dcx=[m["cam"][k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx")]
    a,t=np.deg2rad([m["pitch"],m["yaw"]])
    n=np.r_[0.,-np.cos(a),-np.sin(a)]
    basis=np.column_stack(([1.,0.,0.],np.cross(n,[1.,0.,0.])))
    center=m["z"]*np.r_[m["du"]/fx,m["dv"]/fy,1.]
    L,W,H=m["dims"]
    b=H/2.-n@center
    q=np.r_[center@basis,t,L,W,H]
    world=n,b,basis,(fx,fy,cx,cy,B,dcx)
    uv=[]
    common=[]
    for e in (0,1):
        v,p=panels(q,*world,e)
        uv.append(v)
        common.append({edge for edge in TOP if any(set(edge).issubset(poly) for poly in p[1:])})
    terms=[]
    for i,j in TOP:
        if ((i,j) in common[0])!=((i,j) in common[1]):continue
        line=[v[j]-v[i] for v in uv]
        length=list(map(np.linalg.norm,line))
        cos_x=abs(line[1][1])/length[1]
        def height(tau):
            x,y=(1-tau)*uv[0][i]+tau*uv[0][j]
            d=-fx*B*(n@np.r_[(x-cx)/fx,(y-cy)/fy,1.])/b
            return float(cos_x*d*H/(b-H))
        terms.append(dict(name=f"{i}-{j}",axis=i^j,span=float(min(length)),gap=min(map(height,(.25,.75))),
            inside=(i,j) in common[0]))
    def test(key):
        ideal={v["name"]:[0.,0.] for v in key}
        axes=len({e["axis"] for e in key})==2
        gap=max([0.]+[v["gap"] for v in key])
        accept=axes and gap>.5
        try:
            response=parallax(q,world,m["epiy"],[ideal,ideal])
        except ValueError as exc:
            require(not accept and str(exc)==("no_binocular_height" if axes else "one_crease_direction"),
                    "unexpected gate "+str(exc))
        else:
            require(accept and abs(response["minimum_gap_on_best_axis_px"]-gap)<1e-8,"analytic mismatch")
            flat={v["edge"]:[c[1] for c in v["error_px"]] for v in response["comparisons"]}
            try:parallax(q,world,m["epiy"],[ideal,flat])
            except ValueError as exc:require(str(exc)=="no_binocular_height","flat control")
            else:raise AssertionError("flat projected target accepted")
        return dict(axes=axes,gap=gap,passes=accept)
    return dict(z=m["z"],fx=fx,pitch=m["pitch"],seed=m["seed"],edges=terms,
        pure=test(terms),combined=test([v for v in terms if v["span"]>=7.*m["blur"]+7.]),
        crease=test([v for v in terms if v["inside"]]))


def main():
    a=argparse.ArgumentParser()
    a.add_argument("--check",type=Path)
    args=a.parse_args()
    rows=[check(x["design"]) for x in (plans("near")+plans("far")+poses())[::2]]
    require(len(rows)==120 and sha(TRAIN.read_bytes())==TRAIN_SHA,"training")
    two=(OUT.parent/"ideal_edges_train_v9.json").read_bytes()
    require(sha(two)==TWO,"previous check")
    for a,b in zip(rows,json.loads(two)["rows"],strict=True):
        require((a["seed"],a["fx"])==(b["seed"],b["fx"]) and abs(a["crease"]["gap"]-b["gap_px"])<1e-8
                and a["crease"]["passes"]==b["parallax"] and a["crease"]["axes"]==b["both"],"cross-check")
    groups={}
    for fx,z in sorted({(r["fx"],r["z"]) for r in rows}):
        filtered=[d for d in rows if (d["fx"],d["z"])==(fx,z)]
        require(len(filtered)==20,"unexpected group")
        s={k:{v:sum(d[k][v] for d in filtered) for v in ("axes","passes")} for k in ("pure","combined")}
        gap=float(np.median([r["pure"]["gap"] for r in filtered]))
        groups[f"{int(fx)}_{z}"]=dict(s,n=len(filtered),median_gap_px=gap)
        print(fx,z,s,round(gap,4))
    files=[Path(__file__),ROOT/"software/host_pc/optical_meter_v9.py",ROOT/"software/host_pc/visible_faces_v9.py"]
    raw=encode(dict(train_only=True,physical=False,ideal_geometry=True,source=TRAIN_SHA,crease=TWO,
        files={f.name:sha(f.read_bytes()) for f in files},group=groups,rows=rows))
    f=args.check or TARGET
    if not f.exists() and not args.check:
        with f.open("xb") as fp:fp.write(raw)
    require(f.read_bytes()==raw,"modified")
    print("PASS projected 120 pairs, four-edge model and flat controls",f,sha(raw))


if __name__=="__main__":main()

