"""Local read-only inspection page. Embedded content contains numeric data and measured mesh only."""
from pathlib import Path
import json,base64,math
from contest_mesh_v9 import VERTEX,FACE,basis


def render(model,ply,stats,source):
    if source not in ("offline_test","udp_headless","udp_gui","train"):raise ValueError("inspection_source")
    if not (VERTEX.itemsize==21 and FACE.itemsize==13):raise ValueError("inspection_format")
    head,raw=ply.split(b"end_header\n",1)
    nv,nf=stats["vertices"],stats["triangles"]
    if (len(raw)!=21*nv+13*nf or f"element vertex {nv}\n".encode() not in head or
        f"element face {nf}\n".encode() not in head):raise ValueError("inspection_mesh")
    corners,_,_=basis(model)
    dims=[float(s) for s in model["dimensions_mm"]]
    meta=dict(simulation=source in ("train","offline_test"),frame=int(model["last"]),burst=int(model["n"]),
              corners=corners.tolist(),dims=dims,volume=math.prod(dims)*.001,nv=nv,nf=nf,
              payload=base64.b64encode(raw).decode("ascii"))
    template=Path(__file__).with_name("contest_inspect_v9.html").read_text(encoding="utf8")
    key="__OSC9_DATA__"
    if template.count(key)!=1:raise ValueError("inspection_template")
    safe=json.dumps(meta,separators=(",",":"),allow_nan=False).replace("<",r"\u003c")
    return template.replace(key,safe).encode("utf8")
