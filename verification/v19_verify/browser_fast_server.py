"""In-memory HTTP contract of the production fixed-size E99 receiver."""
import ast
import json
from pathlib import Path
import re
import struct
from types import SimpleNamespace
from urllib.parse import parse_qs, urlsplit


ROOT = Path(__file__).resolve().parents[2]
SERVER = ROOT/"software/host_pc/geometry_v11/studio/server.py"


def ensure(valid):
    if not valid:
        raise AssertionError("synthetic slab server contract")


def synthetic(server):
    # Execute only the actual GET dispatch and send_split() bodies
    # against a recorder. No application imports, network or device classes.
    parsed = ast.parse(server)
    web, = [c for c in parsed.body if isinstance(c, ast.ClassDef) and c.name == "Web"]
    selected = [f for f in web.body if isinstance(f, ast.FunctionDef) and
                f.name in ("do_GET", "send_split")]
    ensure(len(selected) == 2)
    namespace = dict(struct=struct, re=re, parse_qs=parse_qs, urlsplit=urlsplit)
    exec(compile(ast.Module(body=selected, type_ignores=[]), "<synthetic server>", "exec"),
         namespace)
    meta = dict(live=True, key="00000003-0000000000001234-00000005", frame=dict(epoch=99))
    raw, xyz = bytes(640*480*7), bytes(1599*64)

    class Fixture:
        close_connection = False
        send_split = namespace["send_split"]
        do_GET = namespace["do_GET"]

        def __init__(self, path, packet):
            self.path, self.sent = path, 0
            self.server = SimpleNamespace(stream=self, desk=None, history=None, assets={})
            self.status, self.headers, self.pieces = 0, {}, []
            self.wfile = SimpleNamespace(write=self.pieces.append)
            self.packet = packet

        def authorized(self):
            return True

        same_origin = authorized

        def head(self, after, with_points):
            ensure(after == "x" and with_points in ("split", True))
            return meta, self.packet

        def send_header(self, key, value):
            self.headers[key] = value

        def end_headers(self):
            pass

        def send_response(self, code):
            self.status = code

        def reply(self, code, mime):
            self.status = code

        def send(self, obj, pixels):
            ensure(obj is meta and pixels is raw)
            self.status = 200

    checks = 0

    def attempt(query, code, packet=(raw, xyz)):
        nonlocal checks
        fixture = Fixture("/live?after=x&"+query, packet)
        fixture.do_GET()
        ensure(fixture.status == code and fixture.sent == int(code == 200))
        if code != 200:
            ensure(not fixture.pieces and not fixture.headers)
        checks += 1
        return fixture

    small = json.dumps(meta, separators=(",", ":")).encode("utf-8")
    for length, want in [(len(small), 8192), (8192, 8192), (8193, 16384), (16384, 16384),
                         (16385, 32768), (32769, 65536), (65537, 128000), (128000, 128000)]:
        blob = small.ljust(length, b" ")
        namespace["encode"] = lambda _, data=blob: data
        for enabled in (False, True):
            expected = want if enabled else length
            r = attempt("lead=1&slab=1" if enabled else "lead=1", 200)
            head, raster, points = r.pieces
            ensure(raster is raw and points is xyz and len(head) == expected+4)
            ensure(struct.unpack_from("<I", head)[0] == expected and json.loads(head[4:]) == meta)
            ensure(head[4:] == blob.ljust(expected, b" "))
            ensure(int(r.headers["Content-Length"]) == len(head)+len(raw)+len(xyz))
            ensure(r.headers["X-OmniStereo-Frame"] == meta["key"])
            ensure(r.headers.get("X-OmniStereo-Slab") == ("fixed-v1" if enabled else None))
    namespace["encode"] = lambda _: small.ljust(128001, b" ")
    attempt("lead=1&slab=1", 413)
    attempt("slab=1", 400)
    attempt("lead=1&slab=1&slab=1", 400)
    attempt("lead=1&slab=2", 400)
    attempt("lead=1&slab=1", 500, (raw, b""))
    attempt("lead=1&slab=1", 500, (b"", xyz))
    # Older non-split mode remains unmarked.
    ensure(not attempt("lead=1&slab=1", 200, raw).headers)
    return checks


if __name__ == "__main__":
    n = synthetic(SERVER.read_text(encoding="utf-8"))
    print("PASS", n, "synthetic HTTP fixtures")
