"""Offline example for the PG200 display. Never writes or impersonates a live capture."""
from test_observation_layers import cv2,PointView,Dashboard,examples
from object_wire import np,SIM
from hashlib import sha256


def run():
    cv2.setNumThreads(1)
    base=SIM.parents[1]/"verification/board_test_kit/results_v9"
    i,frame,lock,region=next(examples())
    cloud=PointView()
    dash=Dashboard(lock.cam)
    cloud.focus_samples(region.points,lock.cam)
    for name in ("original","contrast","local"):
        scene=cloud.draw(frame,dash,simulation=True,observed=region)
        ok,data=cv2.imencode(".png",scene)
        if not ok:raise ValueError("cannot encode display")
        target=base/("TRAIN_white_%02d_"%i+name+".png")
        if not target.exists():
            with target.open("xb") as f:f.write(data.tobytes())
        if not np.array_equal(cv2.imread(str(target)),scene):raise ValueError("different display")
        print(target,sha256(target.read_bytes()).hexdigest())
        cloud.switch_observations(frame,region,lock.cam)
    print("PASS offline RTL example")


if __name__=="__main__":run()
