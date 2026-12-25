"""Exercise the untrusted/absent/recovered exposure path in an isolated browser."""
from test_station import Feed,mg,rebind,config,compose,dash,Synthetic,Path,threading,subprocess


def run():
    cam=mg.FrameGeometry(rebind(config()))
    s=Feed()
    f=compose(cam,s.q,s.conf,*s.pair)
    p=dash.Pipeline(Synthetic(f),cam)
    p.cartons=True
    p.hz=30.
    with dash.Server(p,0) as server:
        assert server.server_port!=18613
        ui,mime=server.assets["/"]
        assert b'data-cartons="on"' in ui
        ui=ui.replace(b'<body data-cartons="on">',b'<body data-test="carton" data-cartons="on">')
        server.assets["/"]=(ui,mime)
        t=threading.Thread(target=server.serve_forever,daemon=True)
        t.start()
        try:
            subprocess.run(["node",Path(__file__).with_name("check_carton.cjs"),server.origin,
                            "--synthetic"],check=True,timeout=70)
        finally:server.shutdown()


if __name__=="__main__":run()
