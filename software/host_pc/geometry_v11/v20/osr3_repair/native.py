"""Build the optional Windows packet reconstruction kernel only on request."""
import ctypes as ct
from hashlib import sha256
from pathlib import Path
import os
import subprocess
import tempfile

HERE = Path(__file__).resolve()
CPP = HERE.with_name('column.cpp')
TARGET = HERE.parents[5]/'.sim_out/v20/native'
LIB = TARGET/('column_'+sha256(CPP.read_bytes()).hexdigest()[:20]+'.dll')
TAG = LIB.with_suffix('.sha256')


def connect():
    if not (LIB.is_file() and LIB.resolve() == LIB and TAG.is_file() and TAG.resolve() == TAG
            and TAG.read_text('ascii').strip() == sha256(LIB.read_bytes()).hexdigest()):
        raise ValueError('missing verified O3P1 column library')
    lib = ct.CDLL(str(LIB))
    p,n = ct.c_void_p,ct.c_uint
    lib.pg_o3_column.argtypes = [p,n]*3 + [ct.c_char_p,n]*2 + [n,n,ct.c_char_p,n,p,n]
    lib.pg_o3_column.restype = ct.c_int
    return lib


def build():
    if os.name != 'nt' or ct.sizeof(ct.c_void_p) != 8 or TARGET.resolve() != TARGET:
        raise SystemExit('Windows x64 only')
    TARGET.mkdir(parents=True,exist_ok=True)
    if not LIB.exists() and not TAG.exists():
        compiler = Path(os.getenv('PG200_MINGW','D:/computer/mingw64/bin'))/'g++.exe'
        with tempfile.TemporaryDirectory(dir=TARGET) as temp:
            path = Path(temp)/LIB.name
            subprocess.run([compiler, '-std=c++17', '-O3', '-Wall', '-Wextra', '-Werror',
                            '-static', '-shared', '-Wl,--no-insert-timestamp', '-s', CPP, '-o', path],
                           check=True,timeout=60,creationflags=subprocess.CREATE_NO_WINDOW)
            path.rename(LIB)
            with TAG.open('x',encoding='ascii') as f:
                f.write(sha256(LIB.read_bytes()).hexdigest()+'\n')
    connect()
    print(LIB.name, LIB.stat().st_size, TAG.read_text('ascii').strip())


if __name__ == '__main__':
    build()
