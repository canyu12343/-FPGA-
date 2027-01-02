"""A biased calibration, wrong print size and insufficient separation."""
from unittest import TestCase,main
import support_trial as bench
from camera import np
from geometry_v11.v21.support_sheet.horizontal import inspect
from virtual_rig.geometry import default_camera,support_frame
from virtual_sheet import render


def check(w,rig,delta,pitch,locations):
    f = bench.FOCAL[w]
    cam = default_camera(width=w,baseline_mm=bench.B_SHORT,fx=f,fy=f,d_cx=0.)
    optical = dict(cam,cx=cam['cx']+delta/2.,d_cx=delta)
    up = support_frame(rig.angle)[2]
    pairs = [render(optical,up,rig.height,forward_mm=position,lateral_mm=50.*(i-1),
                    yaw_deg=5.*(i-1),pitch_mm=pitch,seed=851+i)[0]
             for i,position in enumerate(locations)]
    return inspect(*pairs,cam,24.)


def positions(w,rig):
    if rig==bench.NEAR:
        return 535.,995.,700.
    # VGA has less disparity leverage; move the nearest sheet closer.
    return (700.,1230.,990.) if w==640 else (815.,1230.,990.)


class Check(TestCase):
    def test_wrong_scale_is_not_constant(self):
        for w in bench.FOCAL:
            for rig in (bench.NEAR,bench.FAR):
                for d,p in ((0.,24.),(.25,24.),(-.25,24.),(0.,24.24)):
                    with self.subTest(width=w,mount=rig.angle,offset=d,pitch=p):
                        a = check(w,rig,d,p,positions(w,rig))
                        print(w,rig.angle,d,p,a.status,round(a.offset_px,5),
                              round(a.slope_error,5),round(a.check_px,5),flush=True)
                        self.assertFalse(a.calibration_changed or a.metric_authorized)
                        if p!=24.:
                            self.assertEqual(a.status,'check_pitch_or_baseline')
                            continue
                        self.assertLess(abs(a.offset_px-d),.045)
                        self.assertEqual(a.status,'check_horizontal_offset' if d else 'no_action')

    def test_too_little_range(self):
        with self.assertRaisesRegex(ValueError,'short_lever'):
            check(640,bench.FAR,.25,24.,(815.,1230.,990.))


if __name__=='__main__':
    main()
