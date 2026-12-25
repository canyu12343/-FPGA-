"""Physical input and Ethernet driver statistics. No replay, configuration changes or pixel storage."""
from pathlib import Path
import threading,argparse,sys

# Windows spawn unpickles the monitor class by its module name. Earlier
# workspaces also contain a transport_trial and must not shadow this one.
sys.path.insert(0,str(Path(__file__).resolve().parent))


def run(index,seconds,lanes,isolated,reader="direct"):
    from transport_trial import Cable,require,store,sample,Gaps,report,sha,transport_stats,workstation
    from geometry_v11 import isolated_input,queued_reader
    require(Path(sys.modules[Gaps.__module__].__file__).resolve()==Path(__file__).resolve().with_name(
            "transport_trial.py"),"wrong monitor")
    Cable(index).read()
    require(10<=seconds<=3600 and lanes in (0,1,2),"invalid load")
    ts,faults,done=[],[],threading.Event()
    thread=threading.Thread(target=sample,args=(index,ts,done,faults))
    thread.start()
    try:
        dest,dec=workstation.serve(seconds=seconds,monitor=Gaps,workers=lanes,isolated=isolated,reader=reader)
    finally:
        done.set()
        thread.join(10.)
    require(not faults and not thread.is_alive(),"counter failure")
    audit=report(dec,ts)
    data=store(dest/"wire_counts.json",dict(packets=dec.partial,gaps=dec.gaps,samples=ts))
    files=(Path(__file__),Path(__file__).with_name("live_binding.py"),Path(__file__).with_name("transport_trial.py"),
        Path(transport_stats.__file__),Path(isolated_input.__file__),Path(queued_reader.__file__),Path(workstation.__file__))
    store(dest/"wire_report.json",dict(audit,source=data,station=sha(dest/"summary.json"),
        versions={p.name:sha(p) for p in files},workers=lanes,isolated=isolated,reader=reader))
    print("LINK",{k:audit[k] for k in ("expected","observed","missing","hardware_hz",
                                      "rx_hz","partial","cooccurrence","counters")})


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--interface",type=int,required=True)
    cli.add_argument("--seconds",type=int,required=True)
    cli.add_argument("--workers",type=int,choices=(0,1,2),default=2)
    cli.add_argument("--isolate-input",action="store_true")
    cli.add_argument("--reader",choices=("direct","wide","iocp"),default="direct")
    a=cli.parse_args()
    run(a.interface,a.seconds,a.workers,a.isolate_input,a.reader)
