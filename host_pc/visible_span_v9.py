"""Frozen foreground caliper. Raw metrology in the left camera, never an automatic box.
Both endpoints are existing trusted OSC9 Q6 observations in one frame.
"""
import math
from itertools import product
from workstation_depth_v9 import np
from contest_record_v9 import sample_id,dump
from contest_geometry_v9 import camera_ok
from raw_surface_v9 import require
from udp_contest_v9 import reliable

VERSION="visible_span_Q6_v1"


def ray(uvq,cam,change=0):
    u,v,q,flags=uvq
    require(all(type(x) is int for x in uvq) and 0<=u<640 and 0<=v<480 and 0<=flags<256
            and reliable(q,flags),"span_endpoint")
    code=q+change
    d=code/64.-cam["d_cx"]
    require(0<code<6144 and d>0 and math.isfinite(d),"span_depth")
    z=float(cam["baseline_mm"]*cam["fx"]/d)
    xyz=[float((u-cam["cx"])*z/cam["fx"]),float((v-cam["cy"])*z/cam["fy"]),z]
    require(all(math.isfinite(x) for x in xyz),"span_depth")
    return xyz


def measure(key,cam,a,b):
    camera_ok(cam)
    require(len(key)==6 and all(type(v) is int and v>=0 for v in key) and key[1]!=0,"span_profile")
    require(len(a)==len(b)==4 and tuple(a[:2])!=tuple(b[:2]),"same_span_pixel")
    x,y=ray(a,cam),ray(b,cam)
    mm=math.dist(x,y)
    # Numerical sensitivity to one stored code at either or both endpoints.
    # This deliberately excludes lens, matching, pose and selection errors.
    # The axis points plus all four corners are evaluated, not just common shifts.
    try:
        tests=[math.dist(ray(a,cam,i),ray(b,cam,j)) for i,j in product((-1,0,1),repeat=2)]
        swing=max(abs(v-mm) for v in tests)
    except ValueError:
        swing=None
    return dict(kind="visible_span",method=VERSION,frame_key=list(key),points=[list(a),list(b)],
        xyz_mm=[x,y],delta_mm=[v-u for u,v in zip(x,y)],direct_mm=mm,
        change_one_code_mm=swing,automatic=False,field_verified=False)


def get_point(v):
    return [int(v[t]) for t in ("u","v","q","conf")]


def verify_span(item,source,cam,points=None):
    """Recompute using recorded codes. If V was used also check original point membership."""
    key=sample_id(source)
    require(source["width"]==640 and source["height"]==480 and source["frac"]==6 and
        list(key)==item.get("frame_key"),"span_source")
    codes=item["points"]
    require(isinstance(codes,list) and len(codes)==2 and all(isinstance(t,list) for t in codes),"span_shape")
    expected=measure(key,cam,*codes)
    require(dump(expected)==dump(item),"span_arithmetic")
    if points is not None:
        for u,v,q,c in codes:
            where=np.flatnonzero((points["u"]==u)&(points["v"]==v))
            require(len(where)==1 and get_point(points[where[0]])==[u,v,q,c],"span_membership")
    return expected


class Caliper:
    def __init__(self):
        self.clear()

    def clear(self):
        self.active=False
        self.binding=None
        self.sprite=None
        self.indices=[]
        self.result=None
        self.message=""
        self.update=0
        self.pending=[]

    def toggle(self,frozen,cam,mode):
        if self.active:
            self.clear()
            return "已退出两点量距"
        if not frozen or frozen[1] is not None or mode!=0 or not cam:
            return "请先用 U 冻结目标，返回原始前景点层"
        frame,_,region=frozen
        region.check(frame,cam)
        self.clear()
        self.active=True
        self.binding=(frame,region,dict(cam))
        return "右键选择两处可见的实测点，Y 退出"

    def layer(self,frame,region,cam,mode):
        if not self.active:return False
        f,r,c=self.binding
        if f is not frame or r is not region or mode!=0 or c!=cam:
            self.clear()
            return False
        region.check(frame,cam)
        return True

    def show(self,sprite):
        require(sprite.shape==(638,1232) and self.active,"span_raster")
        self.sprite=sprite

    def pick(self,x,y):
        if not self.active or self.sprite is None:return
        self.update+=1
        self.message=""
        # Match the exact visible sprite or a measured sprite at most 4
        # display pixels away. Never interpolate Q6 or select through labels.
        a,b=x-24,y-77
        cols,rows=1232,638
        if not (0<=a<cols and 0<=b<rows) or self.sprite[b,a]==-2:
            self.message="请点选标记框之外的实测点"
            return
        lo=max(0,a-4)
        top=max(0,b-4)
        ids=self.sprite[top:b+5,lo:a+5]
        j,i=np.nonzero(ids>=0)
        dist=(j+top-b)**2+(i+lo-a)**2
        if not len(j) or dist.min()>16:
            self.message="光标处没有可见实测点"
            return
        k=np.argmin(dist)
        idx=int(ids[j[k],i[k]])
        f,r,c=self.binding
        v=r.check(f,c)
        require(0<=idx<len(v),"span_index")
        if len(self.indices)==1:
            if self.indices[0]==idx:
                self.message="两处为同一个点，请选择另一处"
                return
            selected=[self.indices[0],idx]
            codes=[get_point(v[i]) for i in selected]
            for u,y,q,flags in codes:
                require(int(f["disp_q"][y,u])==q and int(f["conf"][y,u])==flags,"span_source_changed")
            value=measure(r.key,c,*codes)
            self.indices=selected
            self.result=value
            self.pending.append(value)
        else:
            self.indices=[idx]
            self.result=None

    def pop(self,frozen,cam,mode):
        if not self.pending:return []
        if not frozen or frozen[1] is not None or not self.layer(frozen[0],frozen[2],cam,mode):
            self.clear()
            return []
        result,self.pending=self.pending,[]
        return result



def verify_saved(root,events,locations,manifest,frames,cam):
    """Only a saved V bundle can prove that the selected vertices existed."""
    from foreground_bundle_v9 import original,capture_name,samples,digest
    from contest_record_v9 import verify_sample
    from collections import defaultdict
    import json
    matched=0
    groups=defaultdict(list)
    for item in events:
        key=tuple(item["frame_key"])
        if key in manifest:groups[key].append(item)
    for key,pairs in groups.items():
        name=capture_name(key)
        directory=root/name
        require(directory.resolve().parent==root.resolve() and not directory.is_symlink(),"span_directory")
        data=(directory/"foreground.json").read_bytes()
        require(digest(data)==manifest[key],"span_manifest")
        meta=json.loads(data)
        base=f"pair_{key[3]:08x}_{key[4]:016x}"
        file=directory/(base+".json")
        path=directory/(base+".osc9")
        require(file.resolve().parent==directory.resolve() and path.resolve().parent==directory.resolve() and
                not file.is_symlink() and not path.is_symlink(),"span_sample_path")
        hdr=verify_sample(file)
        body=path.read_bytes()
        require(all(hdr[k]==v for k,v in frames[key].items()) and sample_id(hdr)==key and
                digest(body)==meta["files"][path.name] and digest(file.read_bytes())==meta["files"][file.name],
                "span_payload")
        src=original(hdr,body)
        verts,_=samples(src,locations[key],cam)
        for item in pairs:
            verify_span(item,src,cam,verts)
            matched+=1
    return matched

