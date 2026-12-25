"""Transport checks. No camera or network adapter is required for this test."""
import http.client,subprocess
from live_portal_v10 import (compact,Portal,Server,Viewer,threading,ORIGIN,N,HOME,HEADER,
    np,DTYPE,cv2,json,clock,SHAPE,RAMP,paused)
from local_gallery_v10 import Local

def run():
    page=HOME.read_text(encoding="utf8")
    script=page.split("<script>")[1].split("</script>")[0]
    subprocess.run(["node","--check","-"],input=script.encode(),check=True)
    rng=np.random.default_rng(1024)
    f=np.zeros(SHAPE,dtype=DTYPE)
    for k in DTYPE.names:f[k]=rng.integers(0,256,size=SHAPE,dtype="u1")
    q=f["disp_q"]
    q[:]=rng.integers(0,6144,size=SHAPE,dtype="u2")
    q[3,2]=65535
    mask=(q<6144)&(q>0)&(f["conf"]%3==0)
    l,r=[rng.integers(0,256,size=SHAPE,dtype="u1") for i in range(2)]
    data=(f,mask,l,r)
    for low in (0,1):
        for raw in (0,1):
            for mode in range(4):
                body,pick=compact(data,mode,raw,2,3,low)
                assert pick==(2,3,65535,int(f["conf"][3,2]),False)
                assert sum(map(len,body))==N//2+[N+N//8,N,N,160*214*2][mode]
                source=[f["raw_left"],f["raw_right"]] if raw else [l,r]
                for k,a in enumerate(source):
                    thumb=np.frombuffer(body[k],dtype="u1").reshape(240,320)
                    expected=(a.reshape(240,2,320,2).sum(axis=(1,3))+2)//4
                    assert np.array_equal(expected,thumb)
                if mode==3:
                    pts=np.frombuffer(body[2],dtype="<u2").reshape(160,214)
                    assert np.array_equal(pts,np.where(mask,q,0)[::3,::3])
                    continue
                raster=np.frombuffer(body[2],dtype="u1").reshape(SHAPE)
                if mode==2:assert np.array_equal(raster,l)
                if mode==1:
                    assert np.array_equal(raster,RAMP[q]) and raster[3,2]==0
                if mode==0:
                    g=np.unpackbits(np.frombuffer(body[3],dtype="u1"),bitorder="little").reshape(SHAPE)
                    assert np.array_equal(g,mask)
                    assert np.array_equal(raster[mask],RAMP[q[mask]])
                    assert np.array_equal(raster[~mask],l[~mask] if low else (l[~mask]*.75).astype("u1"))
    class Fake:
        def __init__(self):self.draws=self.late=self.transmitted=0
        def poll(self,n):
            return "frame",(clock()-(1. if n else 0.),dict(uid=1,low=True),data)
    with Server(("127.0.0.1",0),Viewer) as srv:
        srv.feed=Fake()
        threading.Thread(target=srv.serve_forever,daemon=True).start()
        c=http.client.HTTPConnection("127.0.0.1",srv.server_port,timeout=4)
        def fetch(route,status,**extra):
            headers=dict({"Origin":ORIGIN,"X-OSC9":"v10"},**extra)
            c.request("POST",route,headers=headers)
            a=c.getresponse()
            assert a.status==status and "no-store" in a.getheader("Cache-Control") and not a.getheader("Access-Control-Allow-Origin")
            return a.read()
        path="/display/0/0/0/2/3"
        fetch(path,403,Host="example.invalid")
        fetch(path,403,Origin="https://example.invalid")
        fetch(path,403,**{"Sec-Fetch-Site":"cross-site"})
        fetch("/display/0/0/0/640/0",400)
        for bad in ("/next/0","/../README.md","/display/0/4/2/000/222"):fetch(bad,403)
        if not paused():
            buf=fetch(path,200)
            assert len(buf)==HEADER+499200 and json.loads(buf[:HEADER])["pick"][2]==65535
        assert json.loads(fetch("/display/1/0/0/999/999",200))["state"]=="wait"
        c.close()
        srv.shutdown()
    print("PASS 16 views, exact mask, q6 sampling, same-origin, age veto, JS syntax")
if __name__=="__main__":run()
