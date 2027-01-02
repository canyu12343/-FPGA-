"""Pace unique synthetic matched exposures into a single-owner advisory desk.

This times the host handoff, asynchronous nomination and current probes.
The virtual camera is prepared BEFORE the clock. No wire, device, browser,
physical display or input file. Cannot certify model or acquisition FPS.
"""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import shutil
import tempfile
from time import perf_counter,sleep

import desk_trial as sim
from camera import FOCAL,cases,np
from geometry_v11.v21 import still_kernel,turn_desk as desk


def pause_until(deadline):
    delta = deadline-perf_counter()
    if delta>0.:
        sleep(delta)


def play(tape,n,profile,rate,cam,data,name,engine):
    tape.seek(0)
    duration = 2*n
    events = []
    times = []
    present = []
    votes = []
    with desk.Desk(cam,estimator=engine,compare=still_kernel.compare) as owner:
        start = perf_counter()
        previous = ''
        for i in range(duration):
            if i==n:
                pause_until(start+i/rate)
                off = owner.lost()
                assert off['current'] is None
                events.append((i,'lost',off['count']))
            serial = i+1+2*int(i>=n)
            due = start+(serial-1)/rate
            pause_until(due)
            begin = perf_counter()
            data.flags.writeable = True
            if tape.readinto(memoryview(data).cast('B'))!=data.nbytes:
                raise OSError('short_read')
            data.flags.writeable = False
            before = perf_counter()
            row = owner.push(serial,data,cam,epoch=1)
            end = perf_counter()
            if row['state']!=previous:
                events.append((serial,row['state'],row['reason'],row['count']))
                previous = row['state']
            times.append([(before-begin)*1000.,(end-before)*1000.,(end-due)*1000.])
            if row['current']:
                assert row['votes']>=row['required'] and row['current']['frame']==serial
                assert row['current']['source']>= (n+10 if i>=n else 8)
                present.append(serial)
            if row['current'] and row['votes']==row['required']:
                votes.append((serial,round(1000.*(end-start-(n+2)/rate*int(i>=n)),2)))
        span = perf_counter()-start
        tally = dict(searches=owner.attempts,completed=owner.committed,
                     discarded=owner.discarded)
        shape = [(r.source,r.lengths,r.range_mm,r.volume_cm3) for r in owner.records()]
        before_count = len(owner.records())
        assert owner.lost()['current'] is None and len(owner.records())==before_count
    sample = np.array(times)
    timings = np.round(np.percentile(sample,[50,95,100],axis=0),3).tolist()
    print(json.dumps(dict(simulation=True,advisory_only=True,metric_authorized=False,
        width=cam['width'],profile=profile,method=name,pace=rate,unique_inputs=duration,gap=2,events=events,
        checked=present[:1]+present[-1:],supported_inputs=len(present),
        milestones_id_elapsed_ms=votes,time_s=round(span,4),
        over_slot=int(np.sum(sample[:,2]>1000./rate)),stats=tally,
        p50_p95_max_read_push_due_ms=timings,temp_bytes=duration*data.nbytes,
        peak_mib=sim.trial.budget()),allow_nan=False),flush=True)
    return shape


def run(w,profile,rate,n,compare=False):
    sim.trial.start()
    item = cases()[0]
    root = Path(__file__).resolve().parents[3]
    spool = root/'.sim_out'/'v21'/'desk_clock'
    if spool.resolve()!=spool or shutil.disk_usage(root).free<30*1024**3:
        raise SystemExit('check_workspace_or_space')
    spool.mkdir(parents=True,exist_ok=True)
    # One anonymous, delete-on-close file, synthetic inputs only. Never copy
    # an exposure to fill a second slot, even during the simulated dropout.
    with tempfile.TemporaryFile(mode='w+b',dir=spool,buffering=0) as tape:
        duration = 2*n
        for i,(f,cam,_) in enumerate(sim.shots(item,w,profile,313,duration),1):
            if tape.write(memoryview(f).cast('B'))!=f.nbytes:
                raise OSError('short_write')
            if i%16==0:
                print('rendered',i,'of',duration,'peak',sim.trial.budget(),flush=True)
        assert i==duration and tape.tell()==duration*f.nbytes
        # Resolve the verified kernel before testing an arrival deadline.
        assert still_kernel.compare(f,f)==(0.,0.)
        data = np.empty_like(f)
        del f
        with ExitStack() as stack:
            reference = desk.search.profile
            jobs = [('reference',reference)]
            if compare:
                from geometry_v11.v21 import split_search
                branch = stack.enter_context(split_search.Session())
                candidate = ('split',branch.solve)
                jobs = [jobs[0],candidate,candidate,jobs[0]]
            samples = {}
            for idx,(name,engine) in enumerate(jobs,1):
                result = play(tape,n,profile,rate,cam,data,name,engine)
                for source,dims,distance,volume in result:
                    key = dims,distance,volume
                    assert samples.setdefault(source,key)==key,'changed_on_same_burst'
                if compare:
                    print('run',idx,'current origins',[r[0] for r in result],flush=True)


if __name__=='__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--width',type=int,choices=tuple(FOCAL),required=True)
    p.add_argument('--profile',choices=('ideal','stereo'),default='stereo')
    p.add_argument('--rate',type=int,choices=(30,42,60),default=42)
    p.add_argument('--per-stop',type=int,choices=(32,64,84,96),default=84)
    p.add_argument('--compare',action='store_true',help='same tape, reference/split/split/reference')
    args = p.parse_args()
    run(args.width,args.profile,args.rate,args.per_stop,args.compare)
