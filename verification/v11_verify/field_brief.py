"""Publish a self-contained local briefing from *sealed developer* measurements.

No camera, photos, blind cases, bitstreams or labels available to the solver.
Run on this particular engineering workstation after the signed trials.
"""
from pathlib import Path
import json,hashlib,math
import argparse
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlsplit
from datetime import datetime
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
RECEIPTS=ROOT/"board_test_kit/results_v11"
DEST=ROOT/"output/pdf"
NAME="OmniStereo_PG200_20261223"
FILES=[
 ("contest_20261223_073940_768916/summary.json","57e74ec4bee39977da876ce2e9631ed7943b9001c5b276626cb0d8077580d0d2"),
 ("contest_20261223_142728_905645/summary.json","5be1a85466c324027d5cfc086f6a8a05208cfe2d9e7a8987ae2ff4054a33dc46"),
 ("display_join_20261223_143249_975675.json","1627093c0e88fbc01c5c343b641970e186a3a2ba3390881679b617461aef011f"),
 ("display_join_20261223_143417_676024.json","0cc5c972d137930c4d96329fb3d0ada47341a922b1c8f39e4847167a0eeeda1e"),
 ("isolated_change_20261223_150407_862868.json","51ecbe8c0caa8403098df41a17bc9095992193b1671df214967d6183f14869ef"),
 ("contest_20261223_152118_074485/summary.json","b1169f79f3686007e15d096630cbfab412145921813fc4b915cd02f625dc7ba0")
]


def need(value,label):
    if not value:raise ValueError(label)


def receipt(file,expected):
    path=RECEIPTS/file
    raw=path.read_bytes()
    need(path.resolve()==path and hashlib.sha256(raw).hexdigest()==expected,"altered receipt "+file)
    return json.loads(raw)


def case_data():
    import review_history as book
    summary,rows=book.records()
    table=book.old.get(book.old.local(book.old.session(book.old.SESSION)/"diagnostics"/book.old.REPORT))
    need(book.old.sha(book.old.local(book.old.session(book.old.SESSION)/"diagnostics"/book.old.REPORT))==
         book.old.SCORE_SHA and table["development_only"] and not table["blind_opened"],"sample index")
    ordered=sorted(table["rows"],key=lambda r:(dict(measured=0,earlier=1)[r["partition"]],r["tier_mm"],r["id"]))
    boxes=[]
    for n,e in enumerate(ordered):
        p,s=rows.pop(e["id"][:7])
        need(s["partition"]==e["partition"] and s["tier_mm"]==e["tier_mm"],"partition")
        rec=dict(index=n,measured=e["partition"]=="measured",mm=int(e["tier_mm"]),object=e["object"])
        for name in ("initial","review"):
            model=p[name]
            score=s[name]
            if "dims" not in model:
                need(not score["pass_sides"],"rejected model")
                rec[name]=None
                continue
            est=score["estimate"]
            t=score["truth"]
            err=[100.*abs(a/b-1.) for a,b in zip(est,t,strict=True)]
            need(len(est)==(5 if rec["measured"] else 4) and all(abs(x-y)<1.e-6
                 for x,y in zip(err,score["rel_pct"],strict=True)),"measured score")
            need(abs(math.prod(est[:3])/1000.-est[3])<1.e-4 and
                 all(abs(x-y)<1.e-4 for x,y in zip(est[:3],model["dims"],strict=True)),"box integrity")
            level={500:1.,1000:1.5,2000:2.,3000:3.}[rec["mm"]]
            need((max(err[:3])<level)==score["pass_sides"],"internal limits")
            rec[name]=dict(estimate=est,tape=t,errors=err,ok=bool(score["pass_sides"]),
                           all5=bool(len(err)==5 and max(err)<level),limit=level)
        boxes.append(rec)
    need(len(rows)==6 and all(s is None and "dims" not in p["review"] for p,s in rows.values()),"control")
    need(len(boxes)==21 and sum(bool(r["review"]) for r in boxes)==19 and
          sum(bool(r["review"] and r["review"]["ok"]) for r in boxes[:10])==2 and
          sum(bool(r["review"] and r["review"]["all5"]) for r in boxes[:10])==0,"scope")
    need([e["mm"] for e in boxes[:10]]==[500]*4+[1000]*3+[2000]*2+[3000],"ruler roster")
    need(boxes[9]["review"]["ok"] and not boxes[20]["review"],"paired successes and failures")
    need(summary["measured"]["review"]["total"]==10,"denominator")
    return boxes,book.CHECKSUM


def make():
    morning,afternoon,u,v,d,late=[receipt(*r) for r in FILES]
    for m in [morning,afternoon,u,v,d,late]:
        need(m["stored_images"] is False,"privacy")
    need(morning["totals"]["received"]==7350 and morning["expected"]==7358 and
            afternoon["totals"]["received"]==11976 and afternoon["expected"]==14410 and
            afternoon["totals"]["missing"]==2434,"complete W/T sets")
    need(all(m["epoch"]==99 and m["hardware"] for m in (u,v,d)),"real board")
    need(sum(m["summary"]["confirmed_counts"]["confirmed"] for m in (u,v))==242 and
            sum(m["summary"]["confirmed_counts"]["solid"] for m in (u,v))==0,"HDMI")
    need(d["summary"]["answers"]==dict(weak_floor_consensus=93,no_lower_span=3,broad_motion=18),
         "table support survey")
    need(late["valid_interval"] and late["totals"]["received"]==late["complete"]==14891
         and late["totals"]["missing"]==4093 and late["expected"]==18984
         and round(late["rx_hz"],2)==23.54 and round(late["hardware_hz"],3)==30.016
         and late["solid_hz"]==0,"full stage interval")
    data,sig=case_data()
    document=(HERE/"field_brief.html").read_text("utf8")
    payload=json.dumps(dict(items=data,scores=sig,files=FILES),ensure_ascii=True,allow_nan=False)
    need("<" not in payload and document.count("/*INSERT*/")==1,"unexpected input")
    rendered=document.replace("/*INSERT*/",payload)
    DEST.mkdir(exist_ok=True,parents=True)
    path=DEST/(NAME+".html")
    need(path.resolve()==path and (not path.exists() or
         "data-source=\"E99-local-report\"" in path.read_text("utf8")),"unexpected destination")
    path.write_text(rendered,encoding="utf8")
    print(path,hashlib.sha256(path.read_bytes()).hexdigest(),flush=True)


def show(port):
    files={"/":("text/html; charset=utf-8",DEST/(NAME+".html")),
           "/report.pdf":("application/pdf",DEST/(NAME+".pdf"))}
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            name=urlsplit(self.path).path
            if self.headers.get_all("Host")!=["127.0.0.1:"+str(port)] or name not in files:
                self.send_error(404)
                return
            mime,path=files[name]
            if not path.is_file() or path.resolve()!=path:
                self.send_error(404)
                return
            content=path.read_bytes()
            if (name=="/" and b'data-source="E99-local-report"' not in content) or (
                    name=="/report.pdf" and not content.startswith(b"%PDF-")):
                self.send_error(503)
                return
            self.send_response(200)
            self.send_header("Content-Type",mime)
            self.send_header("X-Content-Type-Options","nosniff")
            self.send_header("Referrer-Policy","no-referrer")
            self.send_header("Cache-Control","no-store")
            self.send_header("Content-Length",str(len(content)))
            self.end_headers()
            self.wfile.write(content)
        def log_message(self,*args):pass
    with ThreadingHTTPServer(("127.0.0.1",port),Handler) as service:
        print("Local brief",service.server_address,datetime.now().isoformat(),flush=True)
        service.serve_forever()


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--serve",type=int)
    o=p.parse_args()
    if o.serve:show(o.serve)
    else:make()
