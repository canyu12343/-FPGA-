"""A static analytic scene with fresh, independently checkable E99 probe noise."""
import struct
import zlib

from exercise_chain import Fixture, TICK, cloud_profile, np, rays, require, support_profile, w
import osr3_codec as fmt
from osr3_fixture import datagrams

N = 64
DELTA = 4  # 1/16 px, within the source's analytic quantization noise


class Still:
    """Only render the one pose needed here, even for Fixture's unused motion slots."""
    def __init__(self):
        scene = rays.Scene(z=1220.)
        self.cam, self.empty, self.pose = scene.cam, scene.empty, scene.render()

    def render(self, offset_px=0):
        return self.pose


def choose(raw, xyz, peak):
    # Keep the certificate's peak, validity counts and all support bits unchanged.
    # Axial support reads a radius-four neighbourhood. No pixel can see two
    # changes when all chosen sites are separated by more than eight pixels.
    points = np.frombuffer(xyz, cloud_profile.POINT)
    codes = raw.reshape(-1)["disp_q"]
    covered = np.zeros((480, 640), bool)
    pairs = []
    for j in np.flatnonzero((points["slot"] != 255) & (points["conf"] & 1)):
        i = int(j)//8*192 + int(points[j]["slot"])
        y, x = divmod(i, 640)
        if covered[y, x] or int(codes[i])+DELTA >= peak:
            continue
        covered[max(0, y-8):y+9, max(0, x-8):x+9] = True
        pairs.append((i, int(j)))
    test = raw["disp_q"].copy()
    test.ravel()[[i for i, _ in pairs]] += DELTA
    changed = support_profile.reference(test, raw["conf"]) != (raw["conf"] & 1)
    safe = []
    for i, j in pairs:
        y, x = divmod(i, 640)
        if not changed[max(0, y-4):y+5, max(0, x-4):x+5].any():
            safe.append((i, j))
    require(len(safe) >= N, "not enough independent E99 probes")
    return np.array(safe, dtype=np.intp)[np.linspace(0, len(safe)-1, N, dtype=int)].T


class Source:
    def __init__(self, eyes='frozen'):
        # The preflight decoder is discarded. Neither calibration exposure
        # can be published or counted by the fresh, timed Stream.
        require(eyes in ('frozen','noisy'), 'unexpected fixture')
        still = Still()
        self.lighting = None
        pre = Fixture(still, "OSR3")
        self.block = pre.make(1, "place")
        pre.send(self.block)
        f = pre.view.ring[-1]
        self.raw = np.frombuffer(f["raw"], w.DTYPE).reshape(480, 640).copy()
        self.xyz = np.frombuffer(f["xyz8"], "u1").reshape(-1, 8).copy()
        self.wire = self.block[:, 16:16+fmt.LENGTH]
        cert = self.wire[-1, 32:96].tobytes()
        support_profile.verify_support(self.raw["disp_q"], self.raw["conf"])
        self.idx, self.slot = choose(self.raw, f["xyz8"], fmt.CERT.unpack(cert)[8])
        self.q = self.raw.reshape(-1)["disp_q"]
        self.base = self.q[self.idx].copy()
        self.probes = list(zip(self.idx.tolist(), self.base.tolist()))
        alternate = self.raw.copy()
        alternate.reshape(-1)["disp_q"][self.idx] += DELTA
        q, c = alternate["disp_q"], alternate["conf"]
        support_profile.verify_support(q, c)
        other = cloud_profile.reference(q, c, pre.geom.wire.constants).tobytes()
        rows = datagrams(alternate.tobytes(), other, cert, 1, pre.geom.wire)

        # Every probe owns one 9-byte OSR3 pair and one 8-byte XYZ record.
        # All other payload bytes are invariant. Interleave both with a new
        # frame number, tick and full CRC for every generated exposure.
        self.image_at = (self.idx[:, None]//fmt.PIXELS,
                         fmt.BODY + (self.idx[:, None] % fmt.PIXELS//2)*9 + np.arange(9))
        self.xyz_at = (self.slot[:, None]//12, 32 + (self.slot[:, None] % 12)*8 + np.arange(8))
        self.images = np.stack([b[self.image_at] for b in (self.wire, rows)])
        self.points = np.stack([b[self.xyz_at] for b in (self.wire, rows)])
        require(np.all(np.any(self.points[0] != self.points[1], axis=1)), "unchanged XYZ probe")
        self.sequence = self.wire[:, 4:8].view(">u4").reshape(-1)
        self.columns = np.arange(N)
        self.prepare(2, b"\xff"*8)
        pre.send(self.block)
        check = pre.view.ring[-1]
        require(check["frame_id"] == 2 and check["raw"] == alternate.tobytes()
                and check["xyz8"] == other, "synthetic encoder disagrees with OSR3")
        del pre
        self.engine = Fixture(still, "OSR3")
        if eyes=='noisy':
            # The reference scene has a 1-pixel integer shift per eye. The
            # timed synthetic encoder must reproduce the fixture's exact
            # raw + rectified border convention and OSR3 byte alignment.
            require(fmt.PIXELS%2==0 and fmt.LENGTH-fmt.BODY==fmt.PIXELS//2*9,'stride')
            self.lighting = still.pose[:2]
            self.symbols = self.wire[:,fmt.BODY:].reshape(fmt.COUNT,-1,9)
            require(np.shares_memory(self.symbols,self.wire),'payload copy')

    def illuminate(self, seq):
        # Two independent draws, just as in rays.sample. No sensor samples,
        # old images, host edits of a received frame or fake model events.
        rng=np.random.default_rng(seq+314159)
        for name,base in zip(('left','right'),self.lighting,strict=True):
            noisy=np.clip(base+rng.integers(-3,4,base.shape,dtype='i1'),0.,255.)
            raw,rect=self.raw['raw_'+name],self.raw[name]
            rect[:]=noisy
            if name=='left':
                raw[:,1:]=rect[:,:-1]
                raw[:,0]=0
                rect[:,-2:]=0
            else:
                raw[:,:-1]=rect[:,1:]
                raw[:,-1]=0
                rect[:,:1]=0
            rect[-1,:]=0
        eyes=self.raw.view('u1').reshape(-1,14)
        end=fmt.LAST*fmt.PIXELS//2
        for word,p in ((self.symbols[:-1],eyes[:end].reshape(fmt.LAST,-1,14)),
                       (self.symbols[-1,:fmt.LAST_PIXELS//2],eyes[end:])):
            # Preserve the two disparity/confidence fragments and all
            # padding in the last datagram. Refresh all four luma bytes.
            word[...,:2]=p[...,:2]
            word[...,4]=(word[...,4]&15)|(p[...,7]<<4)
            word[...,5]=(p[...,7]>>4)|(p[...,8]<<4)
            word[...,6]=(word[...,6]&240)|(p[...,8]>>4)

    def prepare(self, seq, bits=None):
        # Same intended slot, same noise even if another run skipped a slot.
        bits = np.random.default_rng(20261230+seq).bytes(8) if bits is None else bits
        select = np.unpackbits(np.frombuffer(bits, "u1"), bitorder="little")
        self.q[self.idx] = self.base + select*DELTA
        self.xyz[self.slot] = self.points[select, self.columns]
        self.wire[self.image_at] = self.images[select, self.columns]
        self.wire[self.xyz_at] = self.xyz[self.slot]
        if self.lighting is not None:
            self.illuminate(seq)
        self.sequence[:] = seq
        crc = zlib.crc32(self.raw)
        struct.pack_into(">I", self.wire[-1], 24, crc)
        struct.pack_into(">Q", self.wire[-1], 32, seq*TICK)
        return crc, zlib.crc32(self.xyz), *struct.unpack("<II", bits)

    def emit(self, seq):
        when = self.engine.send(self.block)
        require(self.engine.view.ring and self.engine.view.ring[-1]["frame_id"] == seq,
                "synthetic input was not accepted")
        return when
