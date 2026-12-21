"""Offline contract test for the optional observer. No socket or device."""
from train_io import require,np,sha,stamp,OUT,Path,store,cv2
from test_observation_layers import examples
from geometry_v10.surface_monitor import render,valid,loop,PreviewLane,STALE
from collections import Counter
from test_preview_lane import Deferred
import contextlib,io,time,json

class Source:
    closed=False
    failure=""
    def __init__(self,frame):
        self.f=frame
        self.dec=type("Dummy",(),{"counts":{"complete":1}})()
        self.first=True
    def read(self,now):
        if self.first:self.f=dict(self.f,seconds=now)
        return 3,(self.f,),0.,{}
    def drain(self):
        self.first,previous=False,self.first
        return ([self.f] if previous else []),0.

def run():
    state=Counter(received=1)
    seen=set()
    for _,f,lock,_ in examples("white"):
        pool=Deferred()
        lane=PreviewLane(lock,pool)
        lane.poll(3,[f],1.)
        pool.run()
        item=lane.poll(3,[f],1.01)
        require(valid(item,3,[f],1.01),"no result")
        require(not valid(item,4,[f],1.01) and not valid(item,3,[],1.01) and
                not valid(item,3,[dict(f,generation=8)],1.01),"wrong camera")
        seen.add(item[1]["route"])
        image=render(item,3,[f],1.03,0.,state)
        blank=render(None,3,(),1.+STALE+.001,0.,state)
        require(np.array_equal(blank,render(item,3,[f],1.+STALE+.001,0.,state)),"stale overlay")
        require(image.shape==(480,975,3) and not np.array_equal(image,blank),"empty rendering")
        lane.close()
    stream=Source(f)
    log=io.StringIO()
    with contextlib.redirect_stdout(log):
        data=loop(stream,lock,.85,True)
    require(data["complete_frames"]==data["shown_or_logged"]==1 and not
            (data["official_measurement"] or data["field_verified"]),"bad telemetry")
    e=json.loads(log.getvalue())
    require(e["frame_key"]==list(item[1]["frame_key"]) and e["position"]==item[1]["position"],"raw event")
    print("PASS observer, receipt, headless worker, generation change and stale render",sorted(seen))

if __name__=="__main__":run()
