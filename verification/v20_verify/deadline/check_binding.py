"""Win64 two-process binding check, no sensor, replay or file IO."""
from pathlib import Path
import os
import subprocess
import sys
import json

if __name__!='__main__' or os.name!='nt' or not sys.dont_write_bytecode:
    raise SystemExit('use python -B -X utf8 on Win64')
import psutil
from core_split import Binding,topology,partition,require,snapshot


def child():
    p=psutil.Process()
    p.cpu_affinity(json.loads(sys.argv[2]))
    print(json.dumps(dict(cores=p.cpu_affinity(),priority=int(p.nice()),threads=1)),flush=True)
    require(sys.stdin.readline()=='exit\n','pipe')


def check():
    worker=psutil.Process()
    plan=partition(*topology())
    bind=Binding(worker,plan,False)
    try:
        cmd=[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),'child',
             json.dumps(bind.spawn_cpus())]
        with subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                              text=True,creationflags=subprocess.CREATE_NO_WINDOW) as proc:
            try:
                ready=json.loads(proc.stdout.readline())
                bind.bind(psutil.Process(proc.pid),ready)
                seen=bind.verify()
                require(not set(seen['live']['cores']) & set(seen['geometry']['cores']),
                        'overlap')
                print('actual',seen)
            finally:
                if proc.poll() is None:
                    proc.stdin.write('exit\n')
                    proc.stdin.flush()
                    proc.wait(timeout=5)
            require(proc.returncode==0,'exit')
    finally:
        bind.restore()
    require(bind.audit.get('restored')==bind.audit['initial'],'not_restored')
    print('restored',snapshot(worker,plan['original'],bind.prior))


if sys.argv[1:2]==['child']:
    child()
else:
    check()
