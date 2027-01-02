"""Independent generated-coordinate checks and image-only floor recovery."""
from dataclasses import replace
from unittest import TestCase, main

import support_trial as bench
from camera import np
from geometry_v11.v21 import support_sheet as sheet
from geometry_v11.v20 import hd_evidence
from virtual_rig.geometry import default_camera, support_frame, build_scene_geometry
from virtual_sheet import render


class Geometry(TestCase):
    def test_fixed_mount(self):
        for item in bench.cases():
            rig = bench.NEAR if item.distance==500 else bench.FAR
            case = rig.put(item)
            _,_,h,_,_ = build_scene_geometry(
                distance_mm=case.distance,dims_mm=case.dims,cam_true=default_camera(),
                yaw_deg=case.yaw,pitch_deg=case.pitch,aim_offset_deg=case.offset)
            self.assertAlmostEqual(h,rig.height,places=7)

    def test_off_axis_with_roll(self):
        cam = default_camera(width=640,baseline_mm=30.,fx=614.,fy=611.,d_cx=2.5)
        n = support_frame(24.,3.)[2]
        first,second = [render(cam,n,390.,forward_mm=830.,lateral_mm=75.*k,
                               yaw_deg=6.*k,seed=37+k) for k in (-1,1)]
        poses = []
        for pair,truth in (first,second):
            # Truth is used for independent reprojection checks in this test only.
            result = sheet.estimate(truth['uv_left'],truth['uv_right'],cam,24.)
            self.assertLess(abs(result.h-390.),1.e-5)
            self.assertLess(np.linalg.norm(n-result.n),1.e-7)
            recovered = sheet.observe(pair,cam,24.)
            poses.append(recovered)
            self.assertLess(recovered.rms,.18)
            self.assertLess(abs(recovered.h-390.),2.)
        ref = sheet.combine(*poses)
        with self.assertRaisesRegex(ValueError,'move_sheet'):
            sheet.combine(poses[0],poses[0])
        with self.assertRaisesRegex(ValueError,'inconsistent_sheet'):
            sheet.combine(poses[0],replace(poses[1],h=400.))
        with self.assertRaisesRegex(ValueError,'different_setup'):
            sheet.combine(poses[0],replace(poses[1],pitch=24.2))
        chart = hd_evidence.native.Chart((n,390.),cam)
        self.assertIsNot(chart,ref.checked_chart(chart,dict(sigma_px=.1)))
        with self.assertRaisesRegex(ValueError,'camera_changed'):
            ref.checked_chart(hd_evidence.native.Chart((n,390.),dict(cam,fx=620.)),
                              dict(sigma_px=.1))
        with self.assertRaisesRegex(ValueError,'site_moved'):
            ref.checked_chart(hd_evidence.native.Chart((n,420.),cam),dict(sigma_px=.1))

    def test_both_eyes_needed(self):
        cam = default_camera(width=640,baseline_mm=30.,fx=614.,fy=614.,d_cx=0.)
        n = support_frame(22.)[2]
        pair,gt = render(cam,n,400.,forward_mm=900.)
        with self.assertRaisesRegex(ValueError,'epipolar_mismatch'):
            sheet.estimate(gt['uv_left'],gt['uv_right']+[0.,.8],cam,24.)
        with self.assertRaises(ValueError):
            sheet.observe((pair[1],pair[0]),cam,24.)
        with self.assertRaises(ValueError):
            sheet.observe((pair[0],),cam,24.)
        with self.assertRaises(ValueError):
            sheet.observe((pair[0],np.zeros_like(pair[0])),cam,24.)

    def test_physical_scale_is_a_requirement(self):
        cam = default_camera(width=640,baseline_mm=30.,fx=614.,fy=614.,d_cx=0.)
        n = support_frame(22.)[2]
        _,gt = render(cam,n,400.,forward_mm=900.)
        with self.assertRaisesRegex(ValueError,'bad_physical_pitch'):
            sheet.estimate(gt['uv_left'],gt['uv_right'],cam,0.)
        with self.assertRaisesRegex(ValueError,'sheet_reprojection'):
            sheet.estimate(gt['uv_left'],gt['uv_right'],cam,18.)

    def test_real_reference_cannot_be_assumed_in_simulation(self):
        # A small printing error passes reprojection but changes the scale.
        altered = bench.FAR.calibrate(640,pitch=24.24)
        self.assertGreater(abs(altered.height-bench.FAR.height),2.)


if __name__=='__main__':
    main()
