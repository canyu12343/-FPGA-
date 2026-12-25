"""Two synthetic views in a local test server. No camera, replay or file input."""
from test_turn import target,Memory,dash,mg,config,rebind,threading
from dev_pixels import Path
import subprocess

class TwoViews(Memory):
    # A still scene keeps delivering NEW exposures. A repeated identifier
    # correctly times the live UI out before the 1 s second-pose interlock.
    first_at=None
    second_at=None
    def read(self,now):
        if self.first_at is None:self.first_at=now
        if self.second_at is None and self.pipe.pair.first:
            self.views=self.b
            self.second_at=now
            self.base=max(407,115+int((now-self.first_at)*30))
        if self.second_at is not None:
            end=self.base+int((now-self.second_at)*30)
        else:end=107+int((now-self.first_at)*30)
        return 1,[dict(f,seconds=now-(7-k)/30.,frame_id=i,
                       certificate=dict(f["certificate"],tick=i*899517))
                  for k,(i,f) in enumerate(zip(range(end-7,end+1),self.views,strict=True))],30.,dict(complete=end-99)

def test():
    cam=mg.FrameGeometry(rebind(config()))
    scene=TwoViews(target(cam,146,88,100))
    scene.b=target(cam,72,88,400)
    scene.pipe=dash.Pipeline(scene,cam)
    with dash.Server(scene.pipe,0) as server:
        html,mime=server.assets["/"]
        html=html.replace(b"<body>",b'<body data-test="linked">')
        html=html.replace("实测标定 · 尺寸精度待实物核验".encode(),"合成测试".encode())
        server.assets["/"]=(html,mime)
        t=threading.Thread(target=server.serve_forever,daemon=True)
        t.start()
        try:
            subprocess.run(["node",Path(__file__).with_name("check_turn.cjs"),server.origin],timeout=90,check=True)
        finally:server.shutdown()

if __name__=="__main__":test()
