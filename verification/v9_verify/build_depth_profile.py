"""Compile a VGA OSV9 ROM from audited dual-camera calibration or a safe diagnostic identity."""
import argparse,sys,json,hashlib,zlib,struct
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
import calibration_pack_v9 as cp
from calibration_pack_v9 import need,digest

def checked(path,audit,epoch,rows):
    from workstation_osv8_v9 import Calibration
    source=path.resolve(strict=True)
    kit=(ROOT/"verification/teammate_field_kit/captures").resolve()
    need(source.parent.parent==kit and source.parent.name.startswith("calib_")
         and source.name=="calib_640x480.json","expected_original_osv8_calibration")
    need(audit is not None,"capture_audit_required")
    lines=audit.read_text(encoding="utf-8-sig").splitlines()
    need(any(("`"+source.parent.name+"`") in s and "**PASS**" in s for s in lines),"waiting_audit_pass")
    cal=Calibration(source)
    from verify_dataset_integrity import audit_captures
    records,_=audit_captures(kit,dev_only=True)
    need(any(r["dir"]==source.parent.name and (r["calib"] or {}).get("verdict")=="PASS" for r in records),
         "invalid_calibration_pack")
    data=json.loads(source.read_text(encoding="utf-8-sig"))
    nodes,meta,live=cp.build(data,epoch=epoch,buf_rows=rows)
    need(digest(source)==cal.digest,"calibration_changed")
    # Include physically wired eye order in the wire ID, not just K and R.
    tag=hashlib.sha256((meta["calibration_sha256"]+":"+str(int(cal.swap))+":"+cal.digest).encode()).hexdigest()
    live=dict(live,calib_id=int(tag[:8],16))
    need(live["calib_id"] not in (0,0x09000001),"reserved_id")
    return nodes.tobytes(),dict(mode="physical",source=source.as_posix(),source_sha256=cal.digest,
        audit_sha256=digest(audit),profile_sha256=tag,epoch=epoch,swap=cal.swap,wire_id=live["calib_id"],
        internal_id=live["calib_id"],params=meta["hardware_params"],camera=live,
        calibration=meta,measurement_verified=False)

def identity(rows,swap):
    # Grid nodes can point at the outer border. The normal remap valid mask
    # suppresses unsafe neighbours. These constants never enable metric output.
    payload=b"".join(struct.pack("<4h",x*256,y*256,x*256,y*256) for y in range(31) for x in range(41))
    return payload,dict(mode="diagnostic_identity",epoch=1,swap=swap,wire_id=0,internal_id=0x09000001,
        params=dict(IMG_W=640,IMG_H=480,DMAX=96,FRAC=6,BUF_ROWS=rows,LOOKAHEAD_Y=1,
                    LOOKBACK_Y=0,FX_INT=586,FY_INT=586,CX_INT=320,CY_INT=240,FB_MM_Q4=1140122),
        camera=None,measurement_verified=False)

def write_profile(folder,payload,profile):
    need(len(payload)==41*31*8,"grid_length")
    p=profile["params"]
    need((p["IMG_W"],p["IMG_H"],p["DMAX"],p["FRAC"])==(640,480,96,6),"profile_format")
    packets=list(cp.grid_datagrams(payload,profile["epoch"]))
    stream=b"".join(packets)
    rom=folder/"grid_boot.hex"
    with rom.open("x",encoding="ascii",newline="\n") as f:
        for x in stream:print(f"{x:02x}",file=f)
    crc=zlib.crc32(payload)
    with (folder/"depth_profile.vh").open("x",encoding="ascii",newline="\n") as f:
        for key,val in p.items():print(f"localparam integer V9_{key}={val};",file=f)
        print(f"localparam [15:0] V9_CFG_EPOCH=16'd{profile['epoch']};",file=f)
        for key,val in (("GRID_CRC32",crc),("CALIB_ID",profile["internal_id"]),("WIRE_ID",profile["wire_id"])):
            print(f"localparam [31:0] V9_{key}=32'h{val:08x};",file=f)
        print(f"localparam integer V9_SWAP={int(profile['swap'])},V9_BYTES={len(stream)};",file=f)
        print(f'localparam V9_BOOT_PATH="{rom.resolve().as_posix()}";',file=f)
    profile.update(grid_crc32=crc,payload_sha256=hashlib.sha256(payload).hexdigest(),
        chunks=len(packets),stream_bytes=len(stream),rom_sha256=digest(rom))
    cp.save(folder/"depth_profile.json",profile)
    print(profile["mode"],profile["swap"],profile["wire_id"],hex(crc),len(stream))

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    parser.add_argument("--calibration",type=Path)
    parser.add_argument("--audit",type=Path)
    parser.add_argument("--epoch",type=int,default=1)
    parser.add_argument("--rows",type=int,choices=(16,32,64),default=16)
    parser.add_argument("--swap",action="store_true",help="diagnostic only")
    a=parser.parse_args()
    d=a.directory.resolve(strict=True)
    need((ROOT/".sim_out").resolve() in d.parents,"staging_only")
    if a.calibration:
        need(not a.swap,"eye_order_comes_from_calibration")
        result=checked(a.calibration,a.audit,a.epoch,a.rows)
    else:
        need(a.epoch==1 and not a.audit,"diagnostic_epoch")
        result=identity(a.rows,a.swap)
    write_profile(d,*result)
