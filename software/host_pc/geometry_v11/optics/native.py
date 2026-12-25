"""Optional CPU acceleration. Compilation is an explicit, local build step."""
import ctypes as C
from pathlib import Path
import os
import subprocess
import tempfile
import numpy as np
from udp_contest_v9 import DTYPE
from .. import parcel_native as bridge, field_corner
from ..panels import need

SOURCE = Path(__file__).with_name("rays.cpp")
SO = bridge.LOCAL / ("rays_"+bridge.sha(SOURCE)[:20]+".dll")
TAG = SO.with_suffix(".sha256")
LIB = None


def connect():
    global LIB
    if LIB is not None:
        return True
    if os.name != "nt" or C.sizeof(C.c_void_p)!=8 or not SO.is_file():
        return False
    need(SO.resolve()==SO and TAG.resolve()==TAG and TAG.is_file() and
         TAG.read_text(encoding="ascii").strip()==bridge.sha(SO), "native_hash")
    obj = C.CDLL(str(SO))
    p, n = C.c_void_p, C.c_size_t
    obj.burst_evidence.argtypes = [p,n]*3
    obj.calibrated_scan.argtypes = [p,n,p,n,p,p,p,n,p,n,p,n]
    obj.normal_terms.argtypes = [p,n,n,p,n,p,n]
    obj.fit_walls.argtypes = [p,n,n,p,n,n,p,n]
    LIB = obj
    return True


def build():
    if os.name != "nt" or C.sizeof(C.c_void_p)!=8:
        raise RuntimeError("Optional kernel requires Windows x64")
    bridge.LOCAL.mkdir(parents=True,exist_ok=True)
    need(bridge.LOCAL.resolve()==bridge.LOCAL, "linked_build_directory")
    if not SO.exists() and not TAG.exists():
        with tempfile.TemporaryDirectory(dir=bridge.LOCAL) as temp:
            path = Path(temp)/SO.name
            args = [bridge.COMPILER,"-std=c++17","-O3","-Wall","-Wextra","-Werror","-static",
                    "-shared","-ffp-contract=off","-Wl,--no-insert-timestamp",SOURCE,"-o",path]
            subprocess.run(args,timeout=120,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
            digest = bridge.sha(path)
            path.rename(SO)
            with TAG.open("x", encoding="ascii") as writer:
                writer.write(digest+"\n")
    need(connect(), "native_unavailable")
    return bridge.sha(SO)


class Evidence:
    """Maintain the original grays, median native codes and independent half tests."""
    def __init__(self, frames):
        need(len(frames)==8 and all(v.dtype==DTYPE and v.itemsize==7 and
             v.flags.c_contiguous and v.shape==(480,640) for v in frames), "vga_burst")
        need(connect(),"native_unavailable")
        fields = [(k, DTYPE.fields[k][1]) for k in DTYPE.names]
        need(fields==[("raw_left",0),("raw_right",1),("left",2),("right",3),("disp_q",4),("conf",6)]
             and DTYPE["disp_q"] == np.dtype("<u2"), "unexpected_pixel_layout")
        self.med = np.empty((3,480,640), "u2")
        containers = np.empty((9,480,640), "u1")
        ptrs = (C.c_void_p*8)(*(v.ctypes.data for v in frames))
        status = LIB.burst_evidence(ptrs,frames[0].nbytes,self.med.ctypes.data,self.med.size,
                                    containers.ctypes.data,containers.size)
        need(status==0,"invalid_burst")
        self.pool = containers[3:6]
        self.pairs = containers[:3].view(bool)
        self.observed = (self.med[0],containers[6].view(bool))
        self.eyes = tuple(containers[7:])
        self.items = (frames[-1],frames[3],frames[7])


class Chart(field_corner.Chart):
    """Only projects optical probes. No disparity is resampled."""
    def __init__(self, table, cam):
        super().__init__(table,cam)
        self.scan = [np.r_[self.u,self.n,self.F*self.t,self.F,cam["fy"],
                           cam["cx"]-eye*cam["d_cx"],cam["cy"],eye].astype("f8") for eye in (0,1)]

    def sample(self,image,x,y,a,eye):
        if (LIB is None or image.shape!=(480,640) or image.dtype!=np.uint8 or
                not image.flags.c_contiguous or eye not in (0,1)):
            return super().sample(image,x,y,a,eye)
        xyz = np.broadcast_arrays(x,y,a)
        shape = xyz[0].shape
        size = xyz[0].size
        need((0<min(shape) and max(shape)<32767 if len(shape)==2 else 0<size<32767)
             and size<=16777216,"invalid_probe")
        xyz = [np.require(v,dtype="f8",requirements=["C","A"]) for v in xyz]
        result = np.empty(shape,float)
        valid = np.empty(shape,"u1")
        model = self.scan[eye]
        status = LIB.calibrated_scan(model.ctypes.data,model.size,image.ctypes.data,image.size,
                                     *(v.ctypes.data for v in xyz),size,result.ctypes.data,size,
                                     valid.ctypes.data,size)
        need(status==0,"chart_behind_camera")
        return result,valid.view(bool)


def equations(rows,plane):
    need(connect() and rows.flags.c_contiguous and rows.flags.aligned and rows.dtype==np.float64 and
         plane.shape==(3,) and plane.dtype==np.float64 and plane.flags.c_contiguous, "wrong_gram_input")
    result = np.empty(9)
    status = LIB.normal_terms(rows.ctypes.data,len(rows),rows.size,plane.ctypes.data,plane.size,
                              result.ctypes.data,result.size)
    need(status==0 and np.isfinite(result).all(), "invalid_gram")
    a,b,c,d,e,f=result[:6]
    return np.array([[a,b,c],[b,d,e],[c,e,f]]),result[6:]


def walls(x,d,height,count,slopes,intercepts,heights,votes):
    rank = np.argsort(-votes)
    rank = rank[votes[rank]>=180.]
    if not len(rank):
        return ()
    need(connect(), "native_unavailable")
    data = np.column_stack([x,d,height,np.sqrt(np.minimum(count,160.))]).astype("f8",order="C")
    line = np.column_stack([slopes,intercepts,heights,votes])[rank].astype("f8",order="C")
    out = np.empty(43)
    need(data.shape[1]==line.shape[1]==4 and
         LIB.fit_walls(data.ctypes.data,len(data),data.size,line.ctypes.data,len(line),line.size,
                       out.ctypes.data,out.size)==0,"invalid_wall_batch")
    return out[1:].reshape(7,6)[:int(out[0])]
