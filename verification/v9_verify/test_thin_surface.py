"""Adversarial inputs for the current-frame locator. No field images or holdouts."""
from compare_surface import far_data,far_inputs,manifests,inputs,np,cv2,locate,depth_locator
from test_contest_locator import score
from contest_audit_v9 import surface_evidence


def tests():
    known=manifests()
    for group,i in (("near_vga",19),("texture",13),("texture",19),("photo",17)):
        it=known[group][1][i]
        l,r,q,c=inputs(group,i,it)
        for a in (l,r,q,c):a.setflags(write=False)
        good=locate(q,c,it["cam"],(l,r))
        assert good["found"] and good.get("evidence")=="two_eyes_q6_ring",good
        assert score(good,it["info"],it["cam"],l.shape)["pass_roi"]
        if group=="near_vga":
            meta=dict(commit_ms=32.)
            result=dict(good,capture_to_commit_ms=32.,end_to_end_ms=None,detector="q6_surface_v9.1")
            surface_evidence(result,it["cam"],meta)
            for wrong in (dict(u=good["u"]+1.),dict(v=good["v"]-1.),dict(found=False,reason="stale"),
                          dict(ring_points=0),dict(optical_check_px=0),dict(end_to_end_ms=1.)):
                try:surface_evidence(dict(result,**wrong),it["cam"],meta)
                except ValueError:pass
                else:raise AssertionError(wrong)
        assert not locate(np.full_like(q,65535),c,it["cam"],(l,r))["found"]
        assert not locate(q,np.full_like(c,18),it["cam"],(l,r))["found"]
        for views in ((l,r*0),(l*0,r),(r,l),(l,l)):
            alt=locate(q,c,it["cam"],views)
            assert not alt["found"] and "xyz_mm" not in alt,(group,i,alt)
    bank=far_data()
    # A completely flat picture with a box-shaped color change is not an object.
    # Include raw near-horizon aliases and small correlated depth islands.
    for i in (3,21,69):
        it=bank[i]
        l,r,q,c=far_inputs(i,it)
        assert not it["info"]["raised"]
        assert depth_locator(q,c,it["cam"],(l,r))["found"]
        got=locate(q,c,it["cam"],(l,r))
        assert not got["found"] and "xyz_mm" not in got
    # Scene extent and constant brightness may not replace reliable depth.
    y,x=np.indices((480,640))
    desk=np.rint((y*.067+7)*64).astype("u2")
    box=(y>182)&(y<260)&(x>184)&(x<328)
    print_l=np.where(box,194,54).astype("u1")
    print_r=np.roll(print_l,-20,axis=1)
    flags=np.full_like(desk,2,"u1")
    assert not locate(desk,flags,it["cam"],(print_l,print_r))["found"]
    desk[box]+=np.uint16(5)
    assert not locate(desk,flags,it["cam"],(print_l,print_r))["found"]
    print("PASS two-eye and Q6 support, eye mismatch, flat prints, sparse bands, invalid and filled pixels")


if __name__=="__main__":
    cv2.setNumThreads(1)
    tests()
