"""Explicit SSSE3 OSH4 LIVE reader. Importing never compiles or changes defaults."""
import ctypes as ct
from functools import lru_cache
from hashlib import sha256
import os
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
SRC = HERE/'restore.cpp'
CACHE = HERE.parents[4]/'.sim_out/v20/native'


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def names():
    dll = CACHE/('live8_'+digest(SRC)[:20]+'.dll')
    return dll, dll.with_suffix('.sha256')


def identity():
    lib, tag = names()
    if (os.name != 'nt' or ct.sizeof(ct.c_void_p) != 8 or lib.resolve() != lib
            or tag.resolve() != tag or not lib.is_file() or not tag.is_file()
            or SRC.resolve() != SRC):
        raise RuntimeError('verified Win64 LIVE8 library required')
    receipt = digest(lib)
    if tag.read_text('ascii').strip() != receipt:
        raise ValueError('LIVE8 binary changed')
    return lib, receipt


def build():
    if (os.name != 'nt' or ct.sizeof(ct.c_void_p) != 8 or CACHE.resolve() != CACHE
            or SRC.resolve() != SRC):
        raise RuntimeError('Win64 local compilation required')
    CACHE.mkdir(parents=True, exist_ok=True)
    lib, tag = names()
    if not lib.exists() and not tag.exists():
        cc = Path(os.environ.get('PG200_MINGW', 'D:/computer/mingw64/bin'))/'g++.exe'
        with tempfile.TemporaryDirectory(dir=CACHE) as folder:
            output = Path(folder)/lib.name
            subprocess.run([cc, '-std=c++17', '-O3', '-Werror', '-Wall', '-Wextra',
                            '-shared', '-static', '-Wl,--no-insert-timestamp',
                            SRC, '-o', output], cwd=folder, timeout=90, check=True,
                           creationflags=subprocess.CREATE_NO_WINDOW)
            if (lib, tag) != names():
                raise RuntimeError('LIVE8 source changed')
            output.rename(lib)
            with tag.open('x', encoding='ascii') as f:
                f.write(digest(lib)+'\n')
    connect()
    return identity()[1]


@lru_cache(maxsize=1)
def _checked(lib, receipt):
    dll = ct.CDLL(str(lib))
    dll.live8_supported.argtypes = []
    dll.live8_supported.restype = ct.c_int
    if not dll.live8_supported() or identity() != (lib, receipt):
        raise RuntimeError('LIVE8 SSSE3 or identity check failed')
    p, u = ct.c_void_p, ct.c_uint32
    dll.live8.argtypes = [p, u, p, p, p, p, u, u, u]
    dll.live8.restype = ct.c_int
    return dll.live8


def connect():
    """Bind once per receiver. No system changes or global DLL override."""
    return _checked(*identity())


def receiver(binding, **options):
    """Use the normal decoder for packet checks and the full seven-byte STILL."""
    from .. import wire_native, wire
    fast = connect()
    ordinary = wire_native.connect()

    class WithLive:
        def __init__(self):
            self.osh4_span = ordinary.osh4_span

        @staticmethod
        def osh4_restore(src, size, *args):
            fn = fast if size == wire.PAYLOAD*wire.LIVE else ordinary.osh4_restore
            return fn(src, size, *args)

    decoder = wire_native.Decoder(binding, **options)
    if decoder.lib is not ordinary:
        raise RuntimeError('unexpected OSH4 handler')
    decoder.lib = WithLive()
    return decoder
