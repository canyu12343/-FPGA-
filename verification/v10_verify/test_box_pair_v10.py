"""Only synthetic in-memory inputs. Verify the actual local HTTP contract, not an open camera."""
import http.client
import json
import struct
import threading
import time
from unittest import mock
from test_grounded_box_v10 import scene,np,check_q6,closed
import box_station_v10 as app
import live_portal_v10 as portal

class Feed:
    def __init__(self):
        self.index=0
        self.q,self.pair,_=scene(vga=True)
        self.g=self.q[::3,::3].copy()
        self.eyes=[app.cv2.resize(a,(320,240),interpolation=app.cv2.INTER_AREA) for a in self.pair]
        self.conf=np.where(self.q>0,130,0).astype("u1")
        self.step()
    def step(self,age=0,**change):
        self.index+=1
        self.age=age
        self.seq=100+self.index
        self.uid=800+self.index
        self.tick=(1<<59)+self.index*900000
        self.m=dict(uid=self.uid,seen='21:45:08',seq=self.seq,epoch=89,code="A0B0C0D0",
                 tick=str(self.tick),rx=29.6,dim=False,low=False,loc_error=False,glare=False,
                 uptime=100.+self.index/30,absent=2,commit=31.,supported=88.,t=-.06,invalid=9.)
        self.m.update(change)
        self.f=dict(frame_id=self.seq,cfg_epoch=89,calib_id=0,crc32=0xA0B0C0D0,
              certificate={"tick":self.tick},left=self.pair[0],right=self.pair[1],disp_q=self.q,conf=self.conf)
        self.b=(self.f,self.q>0,*self.pair)
    def poll(self,uid):
        return 'frame',(time.perf_counter()-self.age,self.m,self.b)

def tests():
    feed=Feed()
    with mock.patch.object(portal,'paused',return_value=True):assert app.shared(feed,0,True) is None
    r,full=app.shared(feed,0,True)
    assert all(np.array_equal(a,b) for a,b in zip(full,(*feed.pair,feed.q,feed.conf)))
    assert np.array_equal(r[-1],feed.g)
    assert app.shared(feed,feed.uid,False) is None
    for change in (dict(seq=55),dict(tick="0"),dict(code="00000000"),dict(epoch=1),dict(age=.8),dict(age=-.8)):
        feed.step(**change)
        assert app.shared(feed,0,True) is None
    feed.step()
    feed.f['calib_id']=777
    assert app.shared(feed,0,True) is None
    feed.step()
    feed.f['left']=feed.pair[0][1:]
    assert app.shared(feed,0,True) is None
    feed.step()
    def compact(*args):
        result,sample=real(*args)
        return (result[0],result[1],bytes(len(result[2]))),sample
    real=portal.compact
    with mock.patch.object(portal,"compact",compact):assert app.shared(feed,0,True) is None
    def send(path,code,method="POST",**extra):
        c=http.client.HTTPConnection("127.0.0.1",port,timeout=8.)
        try:
            headers={"Origin":f"http://127.0.0.1:{port}","X-OSC9":"v10"}
            headers.update(extra)
            c.request(method,path,headers=headers)
            r=c.getresponse()
            assert r.status==code,(path,r.status)
            assert "no-store" in r.getheader('Cache-Control','') and not r.getheader('Access-Control-Allow-Origin')
            return r.read()
        finally:c.close()
    def frame(kind,last,masked=False):
        a=send(f"/{kind}/{last}",200)
        n=struct.unpack("<I",a[:4])[0]
        meta=json.loads(a[4:4+n])
        assert len(a)==4+n+app.SIZE-app.HEADER and n<=260000
        assert not meta['metric'] and meta['preview'] and meta['precision'] and meta['inspect']==(kind=="inspect")
        for k in ("uid","epoch","seq","code","tick"):assert meta[k]==feed.m[k]
        assert a[4+n:4+n+2*app.EYE]==b"".join(x.tobytes() for x in feed.eyes)
        tail=a[4+n+2*app.EYE:]
        if masked:
            assert not any(tail) and meta['face'] is None
        else:
            assert tail==feed.g.astype("<u2").tobytes()
            f=meta['face']
            assert closed(f) and f['ground']
            check_q6(f,feed.g)
            for section in f["extra"]:check_q6(section,feed.g)
            print(kind,meta['fit'],"ms",f["static"],f['n'],len(f["extra"]))
        return meta
    # A plausible but unconverged update is *not* a publishable result.
    # Check every returned vertex, not only a boolean in the UI.
    table=app.table_view.table
    basic=table.estimate(feed.g,*feed.eyes)
    assert "pose" in basic
    rejected=dict(basic,xyz=[],static={"accepted":True,"converged":False})
    with mock.patch.object(table,"estimate",side_effect=[rejected,basic]):
        obj,_=app.table_view.detect(feed.g,*feed.eyes,full=full)
        assert closed(obj) and not obj['static']
        assert all(any(np.allclose(vertex,x) for x in basic["xyz"]) for vertex in obj["corners"])
    with app.Station(("127.0.0.1",0),app.Handler,feed=feed) as server:
        threading.Thread(target=server.serve_forever,daemon=True).start()
        port=server.server_port
        try:
            health=json.loads(send("/health",200,"GET"))
            assert health['protocol']==3 and health['precision'] and health['state']=='waiting'
            send("/inspect/0",403,Origin="https://not-local.invalid")
            send("/scene/0",403,**{"X-OSC9":"invalid"})
            send("/raw/0",403)
            normal=frame("scene",0)
            send('/scene/'+str(feed.uid),204)
            feed.step()
            static=frame("inspect",normal["uid"])
            assert static["face"]["static"]
            health=json.loads(send("/health",200,"GET"))
            assert health['complete'] and 'points' not in health['face']
            feed.step(dim=True)
            dim=frame("scene",static["uid"],True)
            feed.step(loc_error=True)
            frame("inspect",dim["uid"],True)
            feed.step(age=1)
            send("/scene/0",204)
            assert server.session.last is None
        finally:server.shutdown()
    print("PASS shared input, protocol 3, Q6 samples, no raw export, stalled/wrong/mixed frames and health")
if __name__=="__main__":
    with mock.patch.object(portal,'paused',return_value=False):tests()
