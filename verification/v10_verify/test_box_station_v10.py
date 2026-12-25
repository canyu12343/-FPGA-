"""Loopback protocol and temporal tests. No real camera or UDP service."""
import json,struct,time,threading,http.client
from unittest import mock
from box_fixture_v10 import render,np
import box_station_v10 as app
from test_box_tracker_v10 import check_q6,closed
def frame(q,pair,**meta):
    values=dict(uid=100,seen='23:56:20',seq=700,epoch=7,code="CAFEBABE",tick=str(1<<59),
        mode=3,raw=0,ms=25.,rx=29.5,dim=False,low=False,loc_error=False,glare=False,uptime=10.25)
    values.update(meta)
    hd=json.dumps(values).encode('ascii')
    assert len(hd)<app.HEADER
    return hd.ljust(app.HEADER)+b''.join(p.tobytes() for p in pair)+q.astype('<u2').tobytes()
def run():
    q,pair,_=render(-36,valid=.45)
    good=frame(q,pair)
    assert len(good)==app.SIZE
    assert app.parse_live(good,100) is None
    for bad in [dict(ms=-1.),dict(ms=305),dict(ms=float("nan")),dict(seq=-1),dict(mode=0),
                dict(raw=1),dict(uid=0),dict(tick=123),dict(tick="18446744073709551616"),
                dict(tick=""),dict(epoch=-1),dict(code="0000"),dict(air=0,loc_error="0"),
                dict(rx=float("inf")),dict(dim=1),dict(low=0),dict(uptime=-3)]:
        assert app.parse_live(frame(q,pair,**bad),0) is None
    for bad in [good[:-1],good+b'1',good[:-2]+b'\xff\xff']:
        assert app.parse_live(bad,0) is None
    def reader(n):return app.parse_live(raw[0],n)
    raw=[good]
    with app.Station(("127.0.0.1",0),app.Handler) as server, mock.patch.object(app,"read_live",reader):
        threading.Thread(target=server.serve_forever,daemon=True).start()
        port=server.server_port
        def send(route,status,method='POST',**extra):
            c=http.client.HTTPConnection("127.0.0.1",port,timeout=4.)
            try:
                headers={"Origin":f"http://127.0.0.1:{port}","X-OSC9":"v10"}
                headers.update(extra)
                c.request(method,route,headers=headers)
                r=c.getresponse()
                assert r.status==status,(route,status,r.status)
                assert 'no-store' in r.getheader('Cache-Control','')
                assert not r.getheader('Access-Control-Allow-Origin')
                return r.read()
            finally:c.close()
        def health():return json.loads(send('/health',200,'GET'))
        def decode(prev,seq,img):
            a=send('/object/'+str(prev),200)
            n=struct.unpack('<I',a[:4])[0]
            assert 4+n+2*app.EYE==len(a)
            h=json.loads(a[4:4+n])
            assert 'first' not in h and not h['metric'] and h['seq']==seq
            assert a[4+n:]==b''.join(v.tobytes() for v in img)
            return h
        try:
            assert health()["state"]=='waiting'
            assert send('/',200,'GET')==app.HOME.read_bytes()
            route='/object/0'
            for hdr in [{'Origin':'https://example.invalid'},{'Host':'example.invalid'},{'X-OSC9':'0'},
                        {'Sec-Fetch-Site':'cross-site'},{'Content-Length':'5'}]:
                send(route,403,**hdr)
            for bad in ['/display/0','/../README.md','/object/x','/object/12345678901234567','/object/41/0']:
                send(bad,403)
            with server.gate:send(route,204)
            f=decode(0,700,pair)
            check_q6(f['face'],q)
            assert closed(f['face']) and not f['tracked'] and not health()['age']>.50
            assert 'points' not in str(health())
            high=1<<59
            def choose(i,**kw):
                src=dict(seq=700+i,tick=str(high+900000*i),uid=100+i,uptime=10.25+i/30.)
                src.update(kw)
                raw[0]=frame(q,pair,**src)
            choose(1)
            f=decode(100,701,pair)
            assert f['tracked'] and closed(f['face'])
            send(route,204)
            choose(2,seq=699);send('/object/101',204)
            choose(3,tick=str(high));send('/object/101',204)
            choose(4,dim=True)
            assert decode(101,704,pair)['face'] is None
            choose(5,loc_error=True)
            assert decode(104,705,pair)['face'] is None
            choose(6,epoch=9)
            h=decode(105,706,pair)
            assert not h['tracked'] and h['run']!=f['run']
            choose(7,epoch=9)
            with mock.patch.object(app,'MAX_AGE',1):
                send('/object/106',204)
                assert server.session.last is None
            choose(8,epoch=9)
            assert decode(106,708,pair)['run']!=h['run']
            q0,p0,_=render(empty=True)
            raw[0]=frame(q0,p0,uid=109,seq=709,tick=str(high+9*900000),epoch=9,uptime=10.55)
            assert decode(108,709,p0)['face'] is None
            server.info=(server.info[0],time.perf_counter()-.90)
            assert health()["state"]=="waiting" and 'face' not in health()
            raw[0]=b'?'*len(good)
            send('/object/109',204)
            assert server.session.last is None
        finally:server.shutdown()
    print("PASS no-store loopback, Q6 and eyes, origin, crop, age, epoch, bad telemetry, stale, low light, no external pose")
if __name__=='__main__':run()
