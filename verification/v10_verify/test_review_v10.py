"""Authorised fixtures from the sealed TRAIN protocol suite, with no real device."""
from train_io import ROOT,SIM,stamp,sha,Path,require,get,catalog,image,np,cv2
from test_observation_layers import examples
from test_foreground import Session,Receiver,receipt,patch,LiveSurface,freeze,METHOD
from foreground_bundle_v9 import save
from contest_record_v9 import save_sample
from recorded_pairs_v10 import checked,decode
from review_v10 import session,allowed_output,safe_json,inspect
from sampled_mesh_v10 import verify_measurements,VERTEX
from pathlib import Path
import tempfile,json

def blocked(fn,why):
    try:fn()
    except (ValueError,OSError) as e:
        require(why in str(e),repr(e)+" expected "+why)
        return
    raise AssertionError("not rejected: "+why)

def replay(folder,frame,lock,with_foreground):
    lock.signature=["fixture"]*3
    s=Session(folder,lock.profile,lock,"udp_gui",detector=METHOD)
    rx=Receiver(lock.profile)
    rx.receipts.append(receipt(frame))
    rx.dec.counts["complete"]=1
    s.collect(rx)
    if with_foreground:
        live=LiveSurface(lock,s)
        with patch("contest_station_v9.time.perf_counter",return_value=1.01):
            event=live.publish(live.key_for(0,frame),frame,live.compute(frame))
        region=freeze(frame,event,lock)
        s.action(save(s,frame,region,lock))
    name=save_sample(folder,frame)
    s.action(dict(kind="saved",name=name))
    s.finish(rx,1.1,"")
    return folder/(name+".osc9")

def run():
    require("</script>" not in safe_json({"x":"</script>"}),"html_injection")
    for name in ("01_code","datasets_external","teammate_field_kit","verification/teammate_field_kit"):
        blocked(lambda:allowed_output(ROOT/name/"new"),"read_only_tree")
    for name in ("white","near_vga"):
        with tempfile.TemporaryDirectory(dir=SIM) as td:
            base=Path(td)
            root=base/"receipt"
            root.mkdir()
            _,f,lock,_=next(examples(name))
            fpath=replay(root,f,lock,name=="white")
            snapshot={p:sha(p) for p in root.rglob("*") if p.is_file()}
            checks=checked(root)
            require(len(checks["entries"])==1,"duplicate_frame")
            arr=decode(root,checks["entries"][0])
            require(all(np.array_equal(u,f[t]) and not u.flags.writeable for u,t in zip(arr,("left","right","disp_q","conf"))),
                    "bad_decode")
            out=base/"product"
            blocked(lambda:session(root,root/"test"),"read_only_tree")
            blocked(lambda:session(root,out,indices=[0,0]),"invalid_indices")
            a=session(root,out)
            b=session(root,out,check=True)
            require(a==b and a["results"][0]["vertices"]>0,"not_reproducible")
            blocked(lambda:session(root,out),"")
            require({p:sha(p) for p in root.rglob("*") if p.is_file()}==snapshot,"source_mutation")
            path=out/"pair_00000"
            data=get(path/"review.json")
            require(not data["field_verified"] and not data["official_measurement"],"invalid_claim")
            raw=(path/"points.ply").read_bytes().split(b"end_header\n",1)[1]
            v=np.frombuffer(raw,VERTEX).copy()
            verify_measurements(v,arr[0],arr[2],arr[3],lock.cam)
            def verify(t):
                verify_measurements(t,arr[0],arr[2],arr[3],lock.cam)
            blocked(lambda:verify(v[::-1]),"wrong_raster_order")
            tp=v.copy();tp["xyz"][0,2]+=.01
            blocked(lambda:verify(tp),"different_xyz")
            tp=v.copy();tp["q"][0]+=1
            blocked(lambda:verify(tp),"different_code")
            bad=dict(checks["entries"][0],raw_sha="0"*64)
            blocked(lambda:decode(root,bad),"changed_pair")
            raw=fpath.read_bytes()
            fpath.write_bytes(raw[:-1]+bytes([raw[-1]^4]))
            blocked(lambda:checked(root),"sample_content")
            fpath.write_bytes(raw)
            profile=root/"profile.json"
            before=profile.read_bytes()
            profile.write_bytes(before+b" ")
            blocked(lambda:checked(root),"profile.json")
            profile.write_bytes(before)
            with (path/"points.ply").open("ab") as stream:stream.write(b"broken")
            blocked(lambda:session(root,out,check=True),"changed_product_points.ply")
            require(snapshot=={p:sha(p) for p in root.rglob("*") if p.is_file()},"modified_receipt")
            print("PASS",name,checks["entries"][0]["kind"],flush=True)
    inputs,_=catalog()
    item=inputs["0"]
    sample=image(item["raw"])
    meta,vals=inspect(sample,item["cal"],{"scope":"train","index":"0"})
    require(not meta["position"]["found"] and meta["raw_vertices"]==0 and "surface.ply" not in vals,"flat_leak")
    blocked(lambda:inspect(sample,dict(item["cal"],fx=0),{}),"bad_intrinsics")
    blocked(lambda:inspect((sample[0].astype("f"),*sample[1:]),item["cal"],{}),"bad_observation")
    print("PASS negative, invalid inputs, no device or blind data",flush=True)
if __name__=="__main__":run()
