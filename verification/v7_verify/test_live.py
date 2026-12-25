"""Replay transport bytes only. Deliberately no demo sources in the live client."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from workstation_v7 import Live,cloud_view,np
from udp_v5 import run_v6_negative_self_tests
from temporal_v7 import static_pair,fuse_depth,measurement_gate

run_v6_negative_self_tests()
pkts=[bytes.fromhex(s[4:]) for s in Path(sys.argv[1]).read_text().splitlines() if s.startswith('PKT ')]
cfg=dict(width=1280,height=2,fx=1172,fy=1172,cx=640,cy=1,d_cx=0,baseline_mm=30,
         calib_id='test_only',cfg_epoch=27,rectified=True)
live=Live(cfg)
for p in reversed(pkts[:8]):
    live.feed(p,0.)
frame=live.get(.10)
assert frame['frame_id']==1 and frame['right'][1,0]==255 and frame['disp_q'][0,640]==(0x503d^640)
assert live.get(.7) is None
for p in pkts[:8]:live.feed(p,.8)
assert live.get(.9) is None
live.feed(pkts[8][:-1]+bytes([pkts[8][-1]^1]),1.)
assert live.asm.stats['crc_err']==1
for p in pkts[9:]:live.feed(p,1.)
assert live.get(1.) is None
live.feed(pkts[8],1.01)
assert live.get(1.02)['frame_id']==5 and live.skipped==3
frame["disp_q"][:]=32*64
view,lut,ratio=cloud_view(frame,live.intr,.3)
assert ratio==1 and view.shape==(540,960,3)
assert not measurement_gate({"valid":True},(120,160))["valid"]
rng=np.random.default_rng(45)
fs=np.repeat(rng.integers(0,256,(1,2,120,160),dtype=np.uint8),8,axis=0)
assert np.array_equal(static_pair(fs)[0],fs[0])
q=np.full((8,120,160),1200,dtype=np.uint16)
q[0,5,7]=2000
q[-1,4,7]=65535
out=fuse_depth(fs,q)
assert out[5,7]==1200 and out[4,7]==65535
fs[4,1,30:50,40:60]=0
try:
    static_pair(fs)
    raise AssertionError("motion accepted")
except ValueError as exc:
    assert str(exc)=="local_motion"
print("PASS live no stale display, out-of-order, packet loss, CRC, cloud, motion veto")

from empty_desk_v7 import fit_empty_desk, check_desk
from plane_model_v7 import rays_for
intr=dict(fx=310.,fy=310.,cx=160.,cy=120.,baseline_mm=30.397,d_cx=0.)
rays=rays_for((240,320),310.,310.,160.,120.)
for tilt in (16.7,23.5,65.):
    a=np.deg2rad(tilt)
    truth=np.array([0,np.cos(a),np.sin(a)])*25
    desk=rays@truth
    desk[:76]=3.25
    burst=[np.uint16(np.rint(64*(desk+rng.normal(0,.02,desk.shape)))) for _ in range(8)]
    prior=fit_empty_desk(burst,intr)
    now=burst[0].copy()
    now[80:200,110:210]=18*64
    check_desk(prior,now,intr)
    angle=np.rad2deg(np.arccos(np.clip((truth@prior)/np.linalg.norm(prior)/25,-1,1)))
    assert angle<.12,angle
    try:
        check_desk(prior,now+32,intr)
        raise AssertionError("moved desk accepted")
    except ValueError: pass
    print("PASS analytic support",tilt,"angular error",angle)

unstable=dict(valid=True,plane_n=[0.,-.35,-.94],fit=dict(accepted=True,change_fraction=.032))
assert measurement_gate(unstable,(720,1280))["reject_reason"]=="contour_disagreement"
assert not measurement_gate(dict(valid=True,fit={"accepted":False}),(720,1280))["valid"]
print("PASS disagreement is a rejection, never a substitution")
