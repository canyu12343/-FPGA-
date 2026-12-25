"""Build a read-only optical calibration package for the V9 RTL interfaces.
No serial, Ethernet, programmer or hardware access. All lengths in millimetres.
"""
import argparse,binascii,hashlib,json,os,re,site,struct,sys,zlib
from pathlib import Path
import numpy as np
sys.path.append(site.getusersitepackages())
import cv2
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"verification/sim_python"))
from calib_and_lut import generate_compressed_lut,lut_grid_to_pixel_coords_q4
SAVE=ROOT/"verification/board_test_kit/results_v9/calibration_packs"
KIT=ROOT/"verification/teammate_field_kit"
cv2.setNumThreads(1)


def need(ok,label):
    if not ok:raise ValueError(label)


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def save(file,data):
    with file.open("x",encoding="utf8") as f:json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False)


def validated_camera(data):
    """Only use the actual rectified matrices for the captured resolution."""
    if data.get("valid") is True and "size" in data:
        shape=data["size"]
        score=float(data["rms"])
        need(data["train"]>=16 and data["heldout"]>=4 and 0<=data["p95_vertical_px"]<=.5,"heldout_calibration")
    else:
        shape=data.get("image_size",data.get("image_size_captured"))
        score=float(data["rms_stereo_px"])
        if "image_size" in data:need(data.get("verdict")=="PASS","unapproved_calibration")
        need(data["valid_pairs"]>=15 and data.get("source_mode")!="synth","insufficient_pairs")
    W,H=shape
    need((W,H) in {(160,120),(640,480),(960,540),(1280,720)},"unsupported_resolution")
    need(0<=score<=(.25 if W<=200 else .35 if W<=700 else .45),"calibration_RMS")
    need(0<float(data["square_mm"])<1000,"pitch")
    for i in ("1","2"):
        K,D,R=[np.asarray(data[k+i],float) for k in "KDR"]
        need(K.shape==(3,3) and D.size in (4,5,8,12,14) and R.shape==(3,3),"calibration_shape")
        need(all(np.isfinite(m).all() for m in (K,D,R)) and min(K[0,0],K[1,1])>0,"calibration_finite")
        need(np.linalg.det(R)>0 and np.allclose(R@R.T,np.eye(3),atol=.0001),"calibration_rotation")
    p,q=[np.asarray(data[k],float) for k in ("P1","P2")]
    need(p.shape==q.shape==(3,4) and np.isfinite([p,q]).all(),"projection")
    need(min(p[0,0],p[1,1])>0 and np.allclose(p[:,3],0) and np.allclose(p[2],[0,0,1,0])
         and np.allclose(q[:,0:2],p[:,0:2]) and np.allclose(q[1:],p[1:]),"epipolar_geometry")
    need(abs(p[0,1])+abs(p[1,0])<1e-6 and 0<=p[0,2]<W and 0<=p[1,2]<H,"principal_point")
    B=-q[0,3]/q[0,0]
    measured=np.asarray(data.get("T_mm",data.get("T")),float)
    need(measured.size==3 and 27.5<=B<=33 and abs(B-data["baseline_mm"])<.1 and
         abs(np.linalg.norm(measured)-B)<.1,"eye_order_or_baseline")
    dc=float(p[0,2]-q[0,2])
    # CCL's hardware denominator has no cx offset term. Do not silently
    # accept a calibration requiring an unimplemented disparity correction.
    need(abs(dc)<1.e-5,"require_zero_disparity_rectification")
    cam=dict(fx=float(p[0,0]),fy=float(p[1,1]),cx=float(p[0,2]),cy=float(p[1,2]),
             baseline_mm=float(B),d_cx=dc,width=W,height=H)
    return cam


def optical_map(data,shape,i):
    K,D,R,P=[np.asarray(data[k+str(i)],float) for k in "KDRP"]
    x,y=cv2.initUndistortRectifyMap(K,D,R,P,shape,cv2.CV_32FC1)
    need(np.isfinite(x).all() and np.isfinite(y).all(),"nonfinite_map")
    need(min(x.min(),y.min())>-2048 and max(x.max(),y.max())<2047.9375,"grid_out_of_range")
    grid=generate_compressed_lut(x,y)
    need(grid.min()>-32768 and grid.max()<32767,"clipped_grid_node")
    sx,sy=lut_grid_to_pixel_coords_q4(grid,*shape)
    W,H=shape
    # Match remap_bilinear.v: interpolation reads both x+1 and y+1
    # even when a coordinate has zero fractional part.
    legal=(sx>=0)&(sx<16*(W-1))&(sy>=0)&(sy<16*(H-1))
    need(legal.any(),"no_valid_pixels")
    offsets=(sy>>4)-np.arange(H)[:,None]
    dx=abs(sx/16.-x)
    dy=abs(sy/16.-y)
    info=dict(coverage=float(legal.mean()),
              x_p99_px=float(np.percentile(dx[legal],99)),y_p99_px=float(np.percentile(dy[legal],99)),
              max_axis_px=float(max(dx[legal].max(),dy[legal].max())),
              lookahead=max(0,1+int(offsets[legal].max())),lookback=max(0,-int(offsets[legal].min())))
    return grid,info,legal


def build(data,*,epoch,buf_rows=64,frac=6):
    need(isinstance(epoch,int) and 1<=epoch<=65535,"epoch")
    need(frac in (4,6),"fraction")
    need(4<=buf_rows<=256 and buf_rows&(buf_rows-1)==0,"ring_size")
    camera=validated_camera(data)
    w,h=camera["width"],camera["height"]
    L,R=(optical_map(data,(w,h),eye) for eye in (1,2))
    ahead=max(L[1]["lookahead"],R[1]["lookahead"])
    back=max(L[1]["lookback"],R[1]["lookback"])
    # committed > need and wr_row_cur < min_keep_y+BUF_ROWS-2
    needed=ahead+back+3
    need(needed<=buf_rows,f"ring_too_short_{needed}")
    fb=camera["fx"]*camera["baseline_mm"]
    dmax=32 if w==160 else 96
    nodes=np.concatenate((L[0],R[0]),axis=2).astype("<i2")
    config=dict(IMG_W=w,IMG_H=h,DMAX=dmax,FRAC=frac,BUF_ROWS=buf_rows,LOOKAHEAD_Y=ahead,LOOKBACK_Y=back,
                FB_MM_Q4=int(np.rint(fb*(1<<frac))),**{k.upper()+"_INT":int(np.rint(camera[k])) for k in ("fx","fy","cx","cy")})
    need(config["FX_INT"]>0 and config["FY_INT"]>0,"integer_focal_length")
    # Bind projection, active resolution, grid and the actual scale into the ID.
    tag=hashlib.sha256(json.dumps([config,camera],sort_keys=True).encode()+nodes.tobytes()).hexdigest()
    meta=dict(calibration_sha256=tag,hardware_params=config,min_buffer_rows=needed,
              grid_crc32=zlib.crc32(nodes.tobytes()),
              left=L[1],right=R[1],overlap=float(np.mean(L[2]&R[2])),
              q_unit="disparity_px * (1 << FRAC)",node_order="row major int16 LE lx ly rx ry, Q12.4",
              nearest_interior_mm=fb/(dmax-2),range_samples=[
                dict(z_mm=z,disparity=fb/z,interior=1<=fb/z<=dmax-2) for z in (350,500,1000,2000,3000)],
              diagnostic_only=w<640,measurement_verified=False)
    live=dict(**camera,cfg_epoch=epoch,calib_id=int(tag[:8],16),rectified=True,frac=frac)
    need(live["calib_id"]>0,"reserved_calibration_id")
    return nodes,meta,live


def grid_datagrams(payload,epoch):
    """Generate the stop-and-wait transport bytes. ACKs cover one chunk only."""
    need(isinstance(epoch,int) and 1<=epoch<=65535,"epoch")
    need(len(payload)>0 and len(payload)%8==0 and len(payload)<=1<<24,"payload_length")
    for start in range(0,len(payload),1024):
        chunk=payload[start:start+1024]
        body=struct.pack("<HBBHH",0x55aa,0x10,epoch&255,start//1024,len(chunk))+chunk
        yield body+struct.pack("<H",binascii.crc_hqx(body,0xffff))


def export(source,name,epoch,buf_rows=64,audit_path=None):
    need(re.fullmatch("[a-zA-Z0-9_-]{1,64}",name),"name")
    source=source.resolve(strict=True)
    need(source.suffix.lower()==".json" and source.name.startswith("calib"),"provide_calibration_only")
    if (KIT/"captures").resolve() in source.parents:
        need(source.parent.name.startswith("calib_"),"calibration_folder")
        need(audit_path is not None,"capture_audit_required")
        lines=audit_path.read_text(encoding="utf-8-sig").splitlines()
        need(any(("`"+source.parent.name+"`") in s and "**PASS**" in s for s in lines),"no_audit_pass")
        sys.path.insert(0,str(KIT))
        from verify_dataset_integrity import audit_captures
        records,_=audit_captures(KIT/"captures",dev_only=True)
        need(any(r["dir"]==source.parent.name and (r["calib"] or {}).get("verdict")=="PASS" for r in records),
             "invalid_calibration_pack")
    data=json.loads(source.read_text(encoding="utf-8-sig"))
    nodes,meta,live=build(data,epoch=epoch,buf_rows=buf_rows)
    folder=SAVE/name
    folder.mkdir(parents=True,exist_ok=False)
    payload=nodes.tobytes()
    with (folder/"grid_q4_le.bin").open("xb") as f:f.write(payload)
    with (folder/"grid_pair.hex").open("x",encoding="ascii") as f:
        for w in np.frombuffer(payload,dtype="<u8"):print(f"{w:016x}",file=f)
    save(folder/"camera.json",live)
    packets=folder/"lut_packets"
    packets.mkdir()
    for j,body in enumerate(grid_datagrams(payload,epoch)):
        with (packets/f"{j:04d}.bin").open("xb") as f:f.write(body)
    meta.update(chunks=j+1,packet_payload_bytes=1024,
                transport="0x10 row=chunk_id; wait for chunk ACK before next; verify installed after final ACK")
    params=meta["hardware_params"]
    with (folder/"rectified_params.vh").open("x",encoding="ascii") as f:
        print("// Use with the corresponding physical rectification grid only.",file=f)
        for key,value in params.items():print(f"localparam integer V9_{key} = {value};",file=f)
        print(f"localparam [15:0] V9_CFG_EPOCH = 16'd{epoch};",file=f)
        print(f"localparam [31:0] V9_CALIB_ID = 32'h{live['calib_id']:08x};",file=f)
        print(f"localparam [31:0] V9_GRID_CRC32 = 32'h{meta['grid_crc32']:08x};",file=f)
    meta.update(source=source.name,input_sha256=digest(source),epoch=epoch,grid_shape=list(nodes.shape),
                hashes={f.relative_to(folder).as_posix():digest(f) for f in sorted(folder.rglob("*")) if f.is_file()})
    save(folder/"manifest.json",meta)
    print(folder)
    print(json.dumps(meta,ensure_ascii=False))
    return folder


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("calibration",type=Path)
    ap.add_argument("name")
    ap.add_argument("--epoch",type=int,required=True)
    ap.add_argument("--buffer",type=int,default=64)
    ap.add_argument("--audit",type=Path)
    args=ap.parse_args()
    export(args.calibration,args.name,args.epoch,args.buffer,args.audit)

