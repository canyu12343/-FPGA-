"""One bounded Icarus test for O3P1. No PDS project, VCD or camera image."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
HDL = ROOT/'hardware'/'pds_board_vga64'/'contest_v20'/'osr3_repair'


def main(extended):
    cache = ROOT/'.sim_out'/'v20'
    if cache.resolve() != cache or shutil.disk_usage(ROOT).free < 2 << 30:
        raise SystemExit('invalid scratch location or low disk')
    cache.mkdir(exist_ok=True,parents=True)
    env = os.environ.copy()
    suite = Path(os.getenv('PG200_OSS','D:/cerc01/oss-cad-suite'))
    if os.name == 'nt':
        env['PATH'] = os.pathsep.join((str(suite/'bin'), str(suite/'lib'), env['PATH']))
    def run(tool, *args):
        binary = shutil.which(tool, path=env['PATH'])
        if not binary:
            raise SystemExit('missing '+tool)
        output = subprocess.run([binary,*args],env=env,check=True,stdout=subprocess.PIPE,
                                text=True,timeout=150)
        return output.stdout.strip()

    with tempfile.TemporaryDirectory(dir=cache, prefix='o3p1_') as temp:
        exe = Path(temp)/'check.vvp'
        name = 'osr3_repair_v20'
        run('iverilog','-g2012','-Wall','-Wno-timescale','-s','tb_'+name,'-o',exe,
            HDL/(name+'.v'),HDL/('tb_'+name+'.v'))
        result = run('vvp',exe,*(['+extended'] if extended else []))
        expected = 'complete=2 cancelled=1' if extended else 'complete=1 cancelled=0'
        if not result.startswith('PASS O3P1 '+expected+' '):
            raise RuntimeError(result)
        print(result)


if __name__ == '__main__':
    if sys.argv[1:] not in ([],['--extended']):
        raise SystemExit('usage: check_rtl.py [--extended]')
    main(bool(sys.argv[1:]))
