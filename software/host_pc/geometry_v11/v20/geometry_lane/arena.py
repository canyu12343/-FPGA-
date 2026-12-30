"""Single anonymous shared buffer for released 8+3 images, zero scene lookahead.

The reader always detaches to immutable bytes before calling the regular
trackproof binder. No new sources of images or assumed timing are introduced.
"""

from dataclasses import replace
import numpy as np

from .. import wire
from ..trackproof import contract as c

# 8 x (native seven bytes plus the original trust bit as one byte);
# 3 x (Q6 word, confidence, trust, preview). Retain every duplicate:
# transmitted trust values and masks are never silently repaired.
CAPACITY = wire.COUNT * (8 * (wire.DTYPE.itemsize + 1) + 3 * 5)
PLANES = ('q', 'conf', 'trusted', 'preview', 'pixels')


def _blank(f):
    return replace(f, **dict.fromkeys(PLANES))


def put(buffer, burst, tail):
    c.need(len(burst) == 8 and len(tail) == 3 and len(buffer) == CAPACITY, 'arena_size')
    target = np.frombuffer(buffer, 'u1')
    headers = []
    at = 0
    for index, f in enumerate((*burst, *tail)):
        c._planes(f)
        c.need(f.full == (index < 8), 'arena_order')
        if f.full:
            c.need(all(c._same(f.pixels[name], a) for name, a in
                       (('disp_q', f.q), ('conf', f.conf), ('left', f.preview))),
                   'spliced_history_plane')
            fields = f.pixels, f.trusted
        else:
            fields = f.q, f.conf, f.trusted, f.preview
        for a in fields:
            b = at + a.nbytes
            target[at:b] = np.ascontiguousarray(a).view('u1').reshape(-1)
            at = b
        headers.append(_blank(f))
    c.need(at == CAPACITY, 'arena_write')
    return tuple(headers)


def take(buffer, headers):
    c.need(len(buffer) == CAPACITY and len(headers) == 11, 'arena_size')
    data = np.frombuffer(buffer, 'u1')
    pos = 0

    def detached(dtype):
        nonlocal pos
        end = pos + wire.COUNT * np.dtype(dtype).itemsize
        raw = data[pos:end].tobytes()
        pos = end
        return np.frombuffer(raw, dtype).reshape(c.NATIVE)

    frames = []
    for index, f in enumerate(headers):
        c.need(type(f) is wire.Frame and all(getattr(f, k) is None for k in PLANES),
               'embedded_pixels')
        if index < 8:
            p = detached(wire.DTYPE)
            out = replace(f, pixels=p, q=p['disp_q'], conf=p['conf'], preview=p['left'],
                          trusted=detached('?'))
        else:
            out = replace(f, q=detached('<u2'), conf=detached('u1'),
                          trusted=detached('?'), preview=detached('u1'))
        c._planes(out)
        frames.append(out)
    c.need(pos == CAPACITY, 'arena_read')
    return tuple(frames[:8]), tuple(frames[8:])
