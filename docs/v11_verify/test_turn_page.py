"""Two synthetic views in a local test server. No camera, replay or file input."""
from test_turn import target,Memory,dash,mg,config,rebind,threading
from dev_pixels import Path
import subprocess

class TwoViews(Memory):
    def read(self,now):
        if self.pipe.pair.first:self.views=self.b
        return super().read(now)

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
