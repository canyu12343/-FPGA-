"""Loopback synthetic scene changes. Never bind the operator's live port."""
from test_carton_window import Clock,setup,scene,shot,m,dash,threading,Path,subprocess,require,time
from test_side_measure import metadata,angled,screen,build,sm


class Rotation(Clock):
    def advance(self,now):
        while self.start+self.n/30.<=now:
            j=self.n
            t=self.start+j/30.
            sample=self.ok[j//33%len(self.ok)]
            f=dict(sample,frame_id=j,seconds=t,certificate=dict(sample["certificate"],tick=j*900000))
            self.frames=(*self.frames[-7:],f)
            self.events.append(f)
            self.n+=1


def run():
    build()
    pipe,pack,_=setup()
    meta=metadata()
    cam=meta["cam"]=m.camera(pipe.geom)
    poses=list(angled())
    visible=scene(cam,**poses[48])
    a=sm.camera(meta,visible.tobytes())
    shield=screen(meta,visible,a,.79,1.3,near=.93,shade=29)
    solid=scene(cam,**poses[5])
    frames=[pack(x) for x in (solid,shield,scene(cam,fill="poster"),visible)]
    require([sm.solve(meta,x["raw"]).get("reason") for x in frames[:2]]==["verified_carton","visible_side"],
            "expected full and partial controls")
    pipe.rx=Rotation(frames,None,None)
    pipe.parcel_solver=shot.Exposures(roof=True)
    pipe.parcel_solver.live=pipe.parcel_solver.single=sm.solve
    pipe.stream_cartons=True
    pipe.start()
    try:
        with dash.Server(pipe,0) as srv:
            require(srv.server_port!=18613,"separate port")
            page,mime=srv.assets["/"]
            srv.assets["/"]=(page.replace(b"<body ",b'<body data-test="sides" '),mime)
            t=threading.Thread(target=srv.serve_forever,daemon=True)
            t.start()
            try:
                subprocess.run(["node",Path(__file__).with_name("check_side_page.cjs"),srv.origin,
                               "--synthetic"],check=True,timeout=44)
            finally:srv.shutdown();t.join(4)
    finally:pipe.close()


if __name__=="__main__":run()
