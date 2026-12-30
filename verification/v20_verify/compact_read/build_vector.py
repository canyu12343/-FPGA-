"""Build the optional LIVE8 DLL in the ignored native cache. No PDS."""
import shutil
import sys
from pathlib import Path

if __name__ == '__main__':
    if not sys.dont_write_bytecode or not sys.flags.no_user_site:
        raise SystemExit('use -s -B')
    here = Path(__file__).resolve().parent
    if min(shutil.disk_usage(x).free for x in ('C:/', here)) < 20 << 30:
        raise SystemExit('postpone_low_disk')
    sys.path[:0] = [str(here.parent), str(here.parents[2]/'software/host_pc')]
    from rim_accelerate import budget
    budget.LIMIT = 192*budget.MIB
    budget.reserve()
    from geometry_v11.v20 import live_decode
    print('LIVE8', live_decode.build())
    print('peak', budget.check())
