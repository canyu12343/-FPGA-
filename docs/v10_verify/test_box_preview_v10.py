"""Ephemeral synthetic-only UI inspection. No UDP input. Never routes to a live feed."""
from box_fixture_v10 import bf,np,render
from geometry_v10.box_reconstruct_v10 import detect
from box_station_v10 import HOME,Local,ThreadingHTTPServer
import base64,json,time,sys
def page():
    src=HOME.read_text("utf8")
    bf.native.attach()
    q,eyes,_=render(29,-7,1,center=(.25,-.38,14.),sigma=.21,valid=.35)
    y,x=np.indices((240,320))
    for j,a in enumerate(eyes):
        a[(a>197)&(((x+20*j)%26==0)&(y%43>20))]=92
    face=detect(q,*eyes)
    assert face['side'] and face['side']['back']
    data=dict(epoch=0,run=1,uid=1,tick=str(1<<59),code='00000000',seen='--:--:--',fit=0,ms=0,
              rx=None,dim=False,glare=False,loc_error=False,seq=1,face=face,metric=False)
    body=base64.b64encode(b''.join(a.tobytes() for a in eyes)).decode('ascii')
    init="paint("+json.dumps(data,allow_nan=False)+",Uint8Array.from(atob('"+body+"'),c=>c.charCodeAt(0)));"
    init+="hold=true;say('fps','光学仿真');say('seq','模拟轮廓');say('toggle','离线');$('toggle').disabled=true;status('合成 · 双面轮廓',true);"
    assert src.count("model();next();")==1
    src=src.replace('model();next();',init).replace("纸箱识别与三维重建","仿真自检 · 几何模型")
    src=src.replace("实物定位","模拟输入").replace('PG200 · 双目视觉','仅测试 · 无实板').replace('FPGA 视差点','模拟视差点')
    src=src.replace("await fetch(","await (()=>{throw Error('test only')})(")
    assert "fetch(" not in src
    return src.encode()
class TestView(Local):
    def do_GET(self):
        if not self.local() or self.path!='/':return self.reply(b'',code=404)
        self.reply(self.server.static)
if __name__=='__main__':
    if sys.argv[1:]!=['--local-ui-only']:raise SystemExit("temporary synthetic DOM check only")
    with ThreadingHTTPServer(("127.0.0.1",18613),TestView) as h:
        h.static=page()
        print("synthetic display for up to 120 seconds",flush=True)
        end=time.monotonic()+120
        h.timeout=1.
        while time.monotonic()<end:h.handle_request()

