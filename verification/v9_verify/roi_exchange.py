"""Pair two optical sampling assumptions on the same 80 distant TRAIN renders.
This is a hypothetical higher-pixel-density optical mode, not digital zoom.
The raster, Q6 range and all solver settings are left intact.
"""
from temporal_exchange import sha,encode,require,OUT,plans,sources
from temporal_report import check_files
import io,json,zipfile


def poses():
    a=plans("far")
    b=json.loads(encode(a))
    for orig,item in zip(a,b):
        p=item["design"]
        c=p["cam"]
        t=orig["design"]
        require(p["z"] in (2000,3000) and c["fx"]==c["fy"]==586.,"unexpected long range")
        for key in ("fx","fy"):c[key]*=2.
        for key in ("du","dv"):p[key]*=2.
        require(p["du"]/c["fx"]==t["du"]/t["cam"]["fx"] and p["dv"]/c["fy"]==t["dv"]/t["cam"]["fy"],
                "different physical pose")
    return b


def bundle():
    check_files("far")
    files=sources("far")
    files["poses.json"]=encode(poses())
    files["job.json"]=encode(dict(zone="distant_central_field",source="synthetic_train_only",
       files={k:sha(v) for k,v in files.items() if k!="job.json"}))
    return files


def main():
    data=bundle()
    buf=io.BytesIO()
    with zipfile.ZipFile(buf,"w") as z:
        for k,v in sorted(data.items()):
            z.writestr(zipfile.ZipInfo(k,date_time=(2026,1,1,0,0,0)),v,compress_type=zipfile.ZIP_DEFLATED,compresslevel=8)
    body=buf.getvalue()
    path=OUT/("PG200_field2_"+sha(body)[:12]+".zip")
    if not path.exists():
        with path.open("xb") as out:out.write(body)
    require(path.read_bytes()==body,"changed zip")
    with zipfile.ZipFile(path) as z:
        require(z.namelist()==sorted(data) and all(z.read(k)==v for k,v in data.items()),"different files")
    print(path,len(body),sha(body),sha(data["job.json"]))
    print("PASS matched scene centres, identical solver")


if __name__=="__main__":main()

