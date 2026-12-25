"""Build a read-only 640x480 Q6 profile from verified physical calibration.

Does not open cameras, start PDS, load an image, accept arbitrary intrinsics
or change the active diagnostic session. All generated files are private.
"""
from pathlib import Path
import binascii,hashlib,json,math,re,struct,sys,zlib,argparse
import ipad_fit_v10 as pad
from ipad_fit_v10 import ROOT,OUT,load,need,digest,cp,np,cv2
sys.path.extend([str(ROOT/"verification/v9_verify"),str(ROOT/"verification/teammate_field_kit")])
import build_depth_profile as writer
import calib_and_lut as lut
BASE=ROOT/".sim_out/v10/metric_profiles"
KIT=ROOT/"verification/teammate_field_kit"
EPOCH=90
RESERVED={0,0x09000001,0xFADE0001}
NODES=31*41*8
def signature(b):return hashlib.sha256(b).hexdigest()
def fixed(file):
    need(file.resolve()==file and file.is_file(),"missing or redirected "+file.name)
    return digest(file)
def finite(v):return isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v)

def inspect_seal(key,views,holds,receipts,fit,tag,report,v):
    """Check frozen receipts only. Never run the reserved poses through a fitter."""
    need(fit["source_mode"]=="pg200_osc9_raw_corners" and fit["session"]==key
         and fit["size"]==[640,480] and fit["saved_photos"]==0 and fit["receipts"]==receipts,
         "source changed")
    need(fit['runner']==fixed(Path(pad.__file__)) and
         fit["dependencies"]==dict(camera=fixed(Path(cp.__file__)),opencv=cv2.__version__),
         "changed calibration implementation")
    need(20<=len(views)+len(holds)<=32 and 4<=len(holds)==fit['heldout'] and
         all(i%5 for i,_,_ in views) and all(i%5==0 for i,_,_ in holds),"insufficient or mixed split")
    ids=fit["fit_ids"]
    dropped=[r['index'] for r in fit['excluded_fit']]
    retained=[x for x in views if x[0] not in dropped]
    need([r[0] for r in retained]==ids and len(ids)==fit['train'] and len(dropped)<=3
         and len(set(dropped))==len(views)-len(ids)==len(dropped) and pad.eligible(retained),
         "fit selection")
    pitch=fit["square_mm"]
    h=fit["height_7_mm"]
    need(finite(pitch) and 3.<pitch<80. and abs(fit['width_10_mm']-10.*pitch)<1.e-6 and
         (h is None or (finite(h) and abs(h/(7.*pitch)-1.)<=.012)),"pitch")
    errors=np.asarray(fit['errors'],float)
    need(errors.shape==(len(ids),2) and np.all((errors>=0)&(errors<=.65))
         and finite(fit["rms"]) and 0<=fit["rms"]<=.35 and
         27.5<=fit["baseline_mm"]<=33. and 300<fit["fx"]<1400 and
         abs(fit["P1"][0][0]-fit["fx"])<1.e-6 and fit["T"][0][0]<0,"fit gate")
    need(report['accepted'] is True and report['fit_sha256']==tag and len(tag)==64,"held-out receipt")
    metrics={k:value for k,value in report.items() if k not in ("accepted","fit_sha256")}
    p95=metrics["rect_y_px"]["p95"]
    need(finite(p95) and 0<=p95<=.5 and metrics["n"]==54*len(holds)
         and [p["index"] for p in metrics["per_pose"]]==[p[0] for p in holds],"independent vertical error")
    need(v==dict(fit,valid=True,fit_sha256=tag,checks=metrics,p95_vertical_px=p95),
         "calibration differs from sealed fit")
    cp.validated_camera(v)

def ipad(key):
    d,views,held,receipts=pad.read(key)
    need(len(views)>=16 and len(held)>=4,"need at least 20 poses and 4 held-out poses")
    files=[d/x for x in ("fit.json","heldout.json","calib_640x480.json")]
    hashes=[fixed(p) for p in files]
    fit,check,v=map(load,files)
    inspect_seal(key,views,held,receipts,fit,hashes[0],check,v)
    from active_receiver_v10 import build,profile
    b=load(d/"manifest.json")["profile"]
    need(b==build(b["bundle"],b["session"]),"programming or receiving evidence")
    cfg,_,_=profile(b["run"])
    need(cfg.epoch==89 and not cfg.swap and not cfg.calib_id,"raw eye order must be L,R")
    need([fixed(p) for p in files]==hashes and pad.read(key)[-1]==receipts,"changed during audit")
    return v,files[-1],dict(kind="ipad",key=key,fit_sha256=hashes[0],
          heldout_sha256=hashes[1],capture_image=b["image"],image_sha256=b["sha"])

def pack(v,source,source_hash,proof,swap=False):
    nodes,meta,cam=cp.build(v,epoch=EPOCH,buf_rows=256,frac=6)
    rows=next((n for n in (16,32,64,128,256) if n>=meta["min_buffer_rows"]),None)
    need(rows is not None,"VGA remap buffer too short")
    if rows!=256:nodes,meta,cam=cp.build(v,epoch=EPOCH,buf_rows=rows,frac=6)
    tag=signature((meta["calibration_sha256"]+":"+str(int(swap))+":"+source_hash).encode())
    code=int(tag[:8],16)
    prop=dict(mode="physical",source=source.as_posix(),source_sha256=source_hash,
       proof=proof,profile_sha256=tag,epoch=EPOCH,swap=swap,wire_id=code,internal_id=code,
       params=meta["hardware_params"],camera=dict(cam,calib_id=code),
       calibration=meta,measurement_verified=False)
    return nodes.tobytes(),prop

def teammate(key,audit):
    need(re.fullmatch(r"calib_[a-zA-Z0-9_\-]{1,80}",key),"calibration folder")
    need(audit and audit.name=="CAPTURE_AUDIT_REPORT.md" and
         (audit.parent==KIT or KIT/"audit_runs" in audit.parents),"kit audit required")
    report=fixed(audit)
    src=KIT/"captures"/key/"calib_640x480.json"
    tag=fixed(src)
    # The original audit reads only calibration and development data.
    raw,proof=writer.checked(src,audit,EPOCH,256)
    keyinfo=dict(kind="teammate",key=key,audit=audit.as_posix(),audit_sha256=report)
    grid,result=pack(json.loads(src.read_text(encoding="utf-8-sig")),src,tag,keyinfo,proof["swap"])
    need(grid==raw and digest(src)==tag==proof["source_sha256"] and fixed(audit)==report==proof["audit_sha256"],
         "kit changed during audit")
    return grid,result

def plan_rows(grid,p):
    """Both eyes on the actual signed Q12.4 datapath, including the y+1 tap.

    Retain the global, conservative lookback. Only shorten forward waits
    when guaranteed safe. Never get ahead of raw raster order.
    """
    need(len(grid)==NODES,"grid size")
    nodes=np.frombuffer(grid,"<i2").reshape(31,41,4)
    yi,xi=np.mgrid[:31,:41]
    need(not (np.array_equal(nodes[:,:,0],xi*256) and np.array_equal(nodes[:,:,2],xi*256)),
         "identity/row-only grid")
    y=np.arange(480,dtype=np.int32)
    ahead=back=0
    required=y.copy()
    for j in (0,2):
        x,v=cp.lut_grid_to_pixel_coords_q4(nodes[:,:,j:j+2],640,480)
        valid=(0<=x)&(x<639*16)&(0<=v)&(v<479*16)
        base=v>>4
        per_row=np.where(valid,base+1,-1).max(axis=1)
        nearest=np.where(valid,base,480).min(axis=1)
        ahead=max(ahead,int(np.max(per_row-y)))
        back=max(back,int(np.max(y-nearest)))
        required=np.maximum(required,per_row)
    need((ahead,back)==(p['LOOKAHEAD_Y'],p['LOOKBACK_Y']) and
         p['BUF_ROWS']>=ahead+back+3 and p['BUF_ROWS'] in (16,32,64,128,256),"grid storage window")
    upper=np.minimum(y+ahead,479)
    # Prefix maximum is also the earliest supply in a forward scan.
    required=np.maximum.accumulate(required)
    need(np.all((y<=required)&(required<=upper)),"unsafe row frontier")
    raw_aw=14 if ahead<=6 else 15 if ahead<=26 else 16
    # Static screening only. Actual outstanding pixels must be measured
    # with the entire board path, including the CCL drain and both FIFOs.
    return required,dict(raw_aw=raw_aw,raw_capacity=1<<raw_aw,
        addressable=(ahead+1)*640<(1<<raw_aw),advance_rows=ahead,back_rows=back,
        earlier_rows=int((required<upper).sum()),last_wait_rows=int((required==479).sum()),
        original_last_wait_rows=int((upper==479).sum()))

def validate(grid,prop):
    p=prop["params"];c=prop["camera"];meta=prop["calibration"]
    need(prop["mode"]=="physical" and prop["measurement_verified"] is False and
         c["cfg_epoch"]==prop["epoch"]==EPOCH and type(prop["swap"]) is bool and
         c["width"]==640 and c["height"]==480 and c["rectified"] is True and c["frac"]==6
         and 27.5<=c["baseline_mm"]<=33. and abs(c["d_cx"])<1.e-5,"profile")
    need(p==meta["hardware_params"] and p["IMG_W"]==640 and p["IMG_H"]==480 and
         p["FRAC"]==6 and p["DMAX"]==96 and
         p["FB_MM_Q4"]==int(np.rint(c["fx"]*c["baseline_mm"]*64.)) and
         all(p[k.upper()+"_INT"]==int(np.rint(c[k])) for k in ("fx","fy","cx","cy")),"hardware scale")
    cam={k:c[k] for k in ("width","height","fx","fy","cx","cy","d_cx","baseline_mm")}
    identity=signature(json.dumps([p,cam],sort_keys=True).encode()+grid)
    key=signature((identity+":"+str(int(prop["swap"]))+":"+prop["source_sha256"]).encode())
    need(identity==meta["calibration_sha256"] and key==prop["profile_sha256"] and
         prop["internal_id"]==prop["wire_id"]==c["calib_id"]==int(key[:8],16)
         and c["calib_id"] not in RESERVED and zlib.crc32(grid)==meta["grid_crc32"],"ID or grid mismatch")
    timing,info=plan_rows(grid,p)
    need(info["addressable"],"raw join cannot buffer the lookahead")
    return timing,info

def unpack(stream):
    need(len(stream)==10268,"boot size")
    blob=bytearray()
    offset=0
    for i in range(10):
        sz=min(1024,NODES-len(blob))
        need(struct.unpack_from("<HBBHH",stream,offset)==(0x55aa,0x10,EPOCH,i,sz),"boot header")
        end=offset+8+sz
        need(struct.unpack_from("<H",stream,end)[0]==binascii.crc_hqx(stream[offset:end],65535),"CRC16")
        blob.extend(stream[offset+8:end])
        offset=end+2
    need(len(blob)==NODES and offset==len(stream),"boot length")
    return bytes(blob)

def render(folder,grid,prop):
    timing,budget=validate(grid,prop)
    need(folder.resolve()==folder and folder.is_dir(),"staging path")
    rom=folder/"grid_boot.hex"
    wait=folder/"required_rows.hex"
    stream=b"".join(cp.grid_datagrams(grid,EPOCH))
    need(unpack(stream)==grid,"boot sequence")
    bootbytes="".join("%02x\n"%b for b in stream).encode("ascii")
    waits="".join("%03x\n"%int(y) for y in timing).encode("ascii")
    lines=[f"localparam integer V9_{k}={value};" for k,value in prop['params'].items()]
    lines.extend([f"localparam [15:0] V9_CFG_EPOCH=16'd{EPOCH};",
               "localparam [31:0] V9_GRID_CRC32=32'h%08x;"%zlib.crc32(grid),
               "localparam [31:0] V9_CALIB_ID=32'h%08x;"%prop["internal_id"],
               "localparam [31:0] V9_WIRE_ID=32'h%08x;"%prop["wire_id"],
               f"localparam integer V9_SWAP={int(prop['swap'])},V9_BYTES={len(stream)};",
               f'localparam V9_BOOT_PATH="{rom.as_posix()}";',
               f'localparam V9_SCAN_PATH="{wait.as_posix()}";'])
    vh=("\n".join(lines)+"\n").encode("ascii")
    result={"grid_boot.hex":bootbytes,"depth_profile.vh":vh,"required_rows.hex":waits}
    summary=dict(prop,grid_crc32=zlib.crc32(grid),payload_sha256=signature(grid),
          chunks=10,stream_bytes=len(stream),rom_sha256=signature(bootbytes),budget=budget,
          files={k:signature(b) for k,b in result.items()},
          generators={p.name:fixed(p) for p in map(Path,(__file__,pad.__file__,cp.__file__,lut.__file__,writer.__file__))})
    result["depth_profile.json"]=(json.dumps(summary,indent=2,sort_keys=True,ensure_ascii=True,allow_nan=False)+"\n").encode()
    return result

def resolve(kind,key,audit=None):
    if kind=="ipad":
        need(audit is None,"unexpected kit audit")
        v,f,proof=ipad(key)
        return pack(v,f,fixed(f),proof)
    need(kind=="teammate","source")
    return teammate(key,audit)

def verify(folder):
    need(folder.resolve()==folder and folder.parent==BASE and re.fullmatch("[0-9a-f]{64}",folder.name),
         "private profile name")
    f=folder/"depth_profile.json";fixed(f)
    proof=load(f)["proof"]
    source=proof.get("audit")
    grid,prop=resolve(proof["kind"],proof["key"],Path(source) if source else None)
    need(folder.name==prop["profile_sha256"],"profile changed")
    files=render(folder,grid,prop)
    need({p.name for p in folder.iterdir()}==set(files) and
         all(fixed(folder/k)==signature(v) for k,v in files.items()),"compiled files changed")
    need(unpack(bytes.fromhex((folder/"grid_boot.hex").read_text(encoding="ascii")))==grid,"ROM")
    return grid,load(f)

def stage(kind,key,audit):
    grid,prop=resolve(kind,key,audit)
    d=BASE/prop["profile_sha256"]
    need(d.resolve()==d,"unexpected output directory")
    if not d.exists():
        d.mkdir(exist_ok=False,parents=True)
        for k,b in render(d,grid,prop).items():
            with (d/k).open("xb") as fd:fd.write(b)
    return d,verify(d)[1]
def main():
    p=argparse.ArgumentParser(description=__doc__)
    s=p.add_mutually_exclusive_group(required=True)
    s.add_argument("--ipad")
    s.add_argument("--teammate")
    s.add_argument("--verify")
    p.add_argument("--audit",type=Path)
    a=p.parse_args()
    if a.verify:
        need(not a.audit and re.fullmatch("[a-f0-9]{64}",a.verify),"expected profile digest")
        d=BASE/a.verify
        _,out=verify(d)
    else:
        audit=a.audit.absolute() if a.audit else None
        d,out=stage("ipad" if a.ipad else "teammate",a.ipad or a.teammate,audit)
    print("PROFILE ONLY",d)
    print("Q6",out["params"],"budget",out["budget"])
    print("Pending full-path simulation, post-route timing and physical verification.")
if __name__=="__main__":
    try:main()
    except (ValueError,KeyError,TypeError,OSError,IndexError) as exc:
        print("BLOCKED",exc)
        raise SystemExit(2)

