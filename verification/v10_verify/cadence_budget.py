"""Conservative producer->FIFO->MAC estimates for choosing a pacing experiment.

Use measured 192-pixel release times only. Charge six TX clocks for crossing
and issue and 1525 for each outstanding slot incl. returning read-pointer sync.
An estimate, not an SDC constraint, PHY guarantee or a hardware measurement.
"""
from cadence_v10 import verify,parse,OUT,HERE,need,datetime,sha,json,sys,Path
from collections import deque
FIRST=1509
TEST=(1509,2120,2304,2400,2464,2480,2500,2520,2580)
def stream(rows,period,line):
    for n,row in enumerate(rows):
        for t in row["launch"]:
            yield ((t+n*period)*125)//27

def model(rows,line,wait,high):
    runs=list(stream(rows,899517,line))
    peak=0;end=start=-wait;burst=0;idle=0
    backlog=deque()
    previous=None
    urgent=False
    dispatch=[]
    tail=[];hi=0
    for idx,t in enumerate(runs):
        while backlog and backlog[0]<=t:backlog.popleft()
        peak=max(len(backlog)+1,peak)
        earliest=max(start+FIRST,t+6)
        if high:
            # Approximate the synchronized, registered level including 1
            # clock of hysteresis. Bound actual occupancy again in RTL.
            import bisect
            ahead=bisect.bisect_right(runs,earliest-5)-idx
            if ahead>=high:urgent=True
            elif ahead<=high-2:urgent=False
        start=earliest if urgent else max(start+wait,earliest)
        hi+=urgent
        dispatch.append(start)
        if previous is not None:
            gap=start-previous
            if gap<2000:burst+=1
            if gap>=2700:idle+=1
        if idx%1600==1599:tail.append(round((start+1506-t)/125.,3))
        previous=start
        backlog.append(start+1525)
    def most(window):
        i=answer=0
        for j,t in enumerate(dispatch):
            while dispatch[i]<=t-125*window:i+=1
            answer=max(answer,j-i+1)
        return answer
    return dict(interval=wait,high=high,slots=peak,fast=hi,wire_us=max(tail),below_16us=burst,
                peak_100us=most(100),peak_500us=most(500),peak_1ms=most(1000))
def run(name):
    d,exe,cfg=verify(name)
    rows=[]
    for line in (1829,1800):
        f,items=parse(d,line,4)
        for index in (0,1,2,3):
            z=items[index]
            m=[model([z,z,z],line,step,h) for step in TEST for h in ([0,6,8] if step>FIRST else [0])]
            rows.append(dict(line=line,index=index,trace=sha(f),budget=m))
            print(line,index,[(t["interval"],t["high"],t["slots"],t["below_16us"],t["peak_100us"]) for t in m if
                (t["interval"],t["high"]) in ((1509,0),(2400,0),(2464,6),(2480,8))])
    p=OUT/("pace_budget_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    with p.open("x",encoding="utf8") as s:json.dump(dict(parent=name,engine=sha(exe),
       source=sha(Path(__file__)),reader=sha(HERE/"cadence_v10.py"),scenarios=rows,
       synthetic=True,physical=False),s,sort_keys=True,indent=2)
    print(p.name)
if __name__=="__main__":run(sys.argv[1])
