"""Deterministic synthetic checks only. No capture, replay, label or DLL imports."""
from collections import Counter
from dataclasses import replace
from itertools import combinations
from types import SimpleNamespace as NS
import unittest

import field_probe
from field_probe import cv2, np
from pixel_warp import Match, SITES, SQUARE, match, register, verify_cycle
from round_robin import Edge, compare, edges
from surface_metric import Camera, Patch, Refusal, Surface, estimate, project, score, train, ZERO


CAM = Camera(500., 520., 320., 240., 3., 56.)
WALL = (1, 5, 4, 0)
ROOF = (1, 3, 7, 5)
IDENTITY = tuple(range(8))
POSES = ((-.28, -.06, 680., 18.), (.26, .08, 1300., -32.), (.05, .16, 900., 30.))


def perspective(pose):
    """Unit material square to pixels of a tilted 220 x 168 mm print."""
    x, y, depth, degrees = pose
    angle = np.radians(degrees)
    horizontal = np.array([np.cos(angle), 0., np.sin(angle)])*220.
    vertical = np.array([0., 168., 0.])
    center = depth*np.array([x, y, 1.])
    intrinsics = np.array([[CAM.fx, 0., CAM.cx], [0., CAM.fy, CAM.cy], [0., 0., 1.]])
    return intrinsics @ np.column_stack((horizontal, vertical, center-.5*(horizontal+vertical)))


def samples(p, beta, split=0.):
    """Inject a known effective offset using independent ray/plane arithmetic."""
    quad = project(p, SQUARE/95.)[0]
    low, high = np.ceil(quad.min(0)+7.).astype(int), np.floor(quad.max(0)-7.).astype(int)
    low += low % 2
    y, x = np.mgrid[low[1]:high[1]:2, low[0]:high[0]:2]
    uv = np.c_[x.ravel(), y.ravel()]
    loc = np.c_[uv, np.ones(len(uv))] @ np.linalg.inv(p).T
    material = loc[:, :2]/loc[:, 2:]
    valid = ((material > .035) & (material < .965)).all(1)
    uv = uv[valid]
    ideal = CAM.fx*CAM.baseline_mm*loc[valid, 2]
    y = (uv[:, 1]-240.)/520.
    corner = 322./500.
    scale = corner*(corner*corner+(240./520.)**2)
    three = []
    for dt in (0., split, -split):
        d = ideal.copy()
        for _ in range(10):
            x = (uv[:, 0]-320.-d)/500.
            d = ideal + beta[0] + dt + beta[1]*x*(x*x+y*y)/scale
        three.append((d+3.)*64.)
    return uv, np.asarray(three)


def analytical_graph(beta, *, quantize=True, split=0., poses=POSES, sizes=None):
    views, graph = [], {}
    for i, pose in enumerate(poses):
        p = perspective(pose) * (1. if sizes is None else sizes[i])
        uv, raw = samples(p, beta, split)
        codes = np.rint(raw).astype(np.uint16) if quantize else raw
        views.append((p, Surface.fit(CAM, uv, codes)))
    for i, j in combinations(range(len(views)), 2):
        (p, a), (q, b) = views[i], views[j]
        h = q @ np.linalg.inv(p)
        xy = project(p, SITES/95.)[0]
        wall = Match(WALL, WALL, h, Patch.build(a, b, h, xy))
        graph[i,j] = Edge(IDENTITY, (wall,))
    return graph


def painting(seed):
    rng = np.random.default_rng(seed)
    image = rng.normal(128., 54., size=(96, 96)).astype("f")
    return cv2.GaussianBlur(image, (0, 0), .7)


def rendered(pose, shift=0., seed=12, beta=ZERO):
    """Generate real-shaped rectified pixels and a distinct Q6 evidence object."""
    p = perspective(pose)
    right = p.copy()
    right[0] -= CAM.d_cx*p[2]
    right[0, 2] -= CAM.fx*CAM.baseline_mm
    texture = painting(seed)

    def render(projection):
        image = cv2.warpPerspective(texture, projection @ np.diag([1./95., 1./95., 1.]),
                                    (640, 480), borderValue=128.)
        return np.clip(np.rint(image), 0, 255).astype("u1")

    frame = {"left":render(p), "right":render(right)}
    view = NS(uv=np.empty((2, 8, 2)))
    for eye, plane in enumerate((p, right)):
        q = project(plane, SQUARE/95.)[0]
        view.uv[eye, list(WALL)] = q + np.array([shift, -.6*shift])
        view.uv[eye, [k^2 for k in WALL]] = q
    uv, raw = samples(p, beta)
    # Fill the VGA core at all even addresses. Half-validity is checked
    # separately from the unmodified integer median.
    y, x = uv[:, 1], uv[:, 0]
    med = np.zeros((3, 480, 640), np.uint16)
    med[:, y, x] = np.rint(raw).astype("u2")
    ok = med > 0
    ev = NS(med=med, observed=(med[0], ok[0]), pairs=ok)
    counter = Counter()
    result = field_probe.panels([frame]*8, view, [NS(index=WALL, roof=False)], CAM, ev, counter)
    if not result:
        raise AssertionError(counter)
    return result[WALL], p


def rendered_graph(beta):
    panels = [{WALL:rendered(pose, beta=beta)[0]} for pose in POSES]
    links = [NS(i=i, j=j, mapping=IDENTITY,
                patches=(NS(first=WALL, second=WALL), NS(first=ROOF, second=ROOF)))
             for i, j in combinations(range(3), 2)]
    return edges(links, panels)


class NativeGeometry(unittest.TestCase):
    def test_analytic_and_q6_recovery(self):
        for arm, beta in (("offset", (.23, 0.)), ("field", (.20, .35)),
                          ("field", (-.23, -.30))):
            for quantized in (False, True):
                with self.subTest(arm=arm, beta=beta, q6=quantized):
                    graph = analytical_graph(beta, quantize=quantized)
                    fitted, spread = train(graph[0, 1].patches, arm)
                    np.testing.assert_allclose(fitted, beta, atol=.03 if quantized else 2.e-6)
                    self.assertLess(spread, 1.e-10)
                    for key in ((0, 2), (1, 2)):
                        test = graph[key].patches
                        self.assertLess(score(test, fitted)[1], score(test, ZERO)[1]*.2)

    def test_zero_and_common_scale_cancel(self):
        patch = analytical_graph(ZERO, quantize=False)[0, 1].patches[0]
        np.testing.assert_allclose(estimate((patch,), "field"), ZERO, atol=1.e-8)
        wrong_cam = replace(CAM, baseline_mm=CAM.baseline_mm*1.15)
        scaled = replace(patch, a=replace(patch.a, camera=wrong_cam),
                         b=replace(patch.b, camera=wrong_cam))
        np.testing.assert_allclose(scaled.strain(ZERO), patch.strain(ZERO), atol=1.e-12)
        with self.assertRaisesRegex(Refusal, "mixed_calibration"):
            Patch.build(patch.a, scaled.b, np.eye(3), patch.xy)

    def test_low_information_and_parameter_limit(self):
        for perturb in (0., .0001):
            graph = analytical_graph((.23, 0.), poses=(POSES[0], (-.28+perturb, -.06, 680., 18.)))
            for arm in ("offset", "field"):
                with self.assertRaisesRegex(Refusal, "unobservable_field"):
                    train(graph[0, 1].patches, arm)
        graph = analytical_graph((1.3, 0.))
        with self.assertRaisesRegex(Refusal, "offset_limit|no_convergence"):
            train(graph[0, 1].patches, "offset")

    def test_line_and_corrupt_evidence(self):
        xy = np.c_[np.arange(60, 200), np.ones(140)]
        codes = np.full((3, len(xy)), 1700)
        with self.assertRaisesRegex(Refusal, "native_line_only"):
            Surface.fit(CAM, xy, codes)
        codes[0, 44] = 65535
        with self.assertRaisesRegex(Refusal, "bad_native_sample"):
            Surface.fit(CAM, xy, codes)
        valid = np.ones((3, 480, 640), bool)
        valid[1] = False
        fake = NS(med=np.full(valid.shape, 2100, np.uint16), pairs=valid,
                  observed=(None, valid[0]))
        with self.assertRaisesRegex(Refusal, "few_native_samples"):
            field_probe.native_panel(SQUARE+120., CAM, fake)

    def test_all_rotations_and_temporal_disagreement(self):
        good = compare(analytical_graph((.23, 0.)))
        self.assertEqual((good["triangles"], good["rotations"]), (1, 3))
        offset = good["arms"]["offset"]
        self.assertEqual(offset["decisions"], {"improved":3})
        self.assertEqual(offset["all_three_rotations_improved"], 1)
        bad = compare(analytical_graph((.23, 0.), split=.13))["arms"]["offset"]
        self.assertEqual(bad["decisions"], {"train_temporal_disagreement":3})
        self.assertEqual(bad["held_after_train_checks"]["n"], 0)
        self.assertEqual(bad["provisional_including_unstable"]["n"], 3)

    def test_no_inferred_pair_or_mixed_signed_mapping(self):
        graph = analytical_graph((.23, 0.))
        ac = graph.pop((0, 2))
        self.assertEqual(compare(graph)["rotations"], 0)
        graph[0, 2] = replace(ac, mapping=tuple(k^2 for k in IDENTITY))
        arm = compare(graph)["arms"]["offset"]
        self.assertEqual(arm["decisions"], {"inconsistent_signed_cycle":3})
        graph[0, 2] = replace(ac, walls=())
        arm = compare(graph)["arms"]["offset"]
        self.assertEqual(arm["decisions"].get("improved", 0), 0)
        self.assertEqual(sum(arm["decisions"].values()), 3)

    def test_same_appearance_incompatible_physical_print(self):
        # Scale both the second carton and its range, preserving all left
        # pixels and every homography but changing the true stereo depth.
        graph = analytical_graph(ZERO, sizes=(1., 1.20, 1.))
        for arm in ("offset", "field"):
            with self.assertRaises(Refusal):
                train(graph[0, 1].patches, arm)
            with self.assertRaises(Refusal):
                train(graph[1, 2].patches, arm)
            self.assertEqual(compare(graph)["arms"][arm]["all_improved_and_parameters_repeat"], 0)


class PixelAssociation(unittest.TestCase):
    def test_warp_learns_from_pixels_despite_shifted_prior(self):
        a, p = rendered(POSES[0])
        b, q = rendered(POSES[1], shift=1.8)
        found = match(a, b, WALL, WALL)
        uv = found.patch.xy
        ideal = project(q @ np.linalg.inv(p), uv)[0]
        actual = project(found.matrix, uv)[0]
        self.assertLess(np.percentile(np.linalg.norm(actual-ideal, axis=1), 90), .45)
        self.assertFalse(b.train.flags.writeable)
        self.assertFalse(any(im.flags.writeable for im in b.held))

    def test_incorrect_association_and_held_right_rejected(self):
        a, _ = rendered(POSES[0])
        b, _ = rendered(POSES[1], seed=98)
        with self.assertRaisesRegex(Refusal, "no_unique_peak|repeated_print"):
            match(a, b, WALL, WALL)
        correct, _ = rendered(POSES[1])
        broken = replace(correct, held=(correct.held[0], b.held[1]))
        with self.assertRaisesRegex(Refusal, "held_print_disagreement"):
            match(a, broken, WALL, WALL)

    def test_flat_stripes_and_reflection(self):
        x = np.arange(96)
        stripes = np.float32(np.tile(128.+60.*np.sin(x*.8), (96, 1)))
        for texture in (np.zeros_like(stripes), stripes):
            with self.assertRaisesRegex(Refusal, "weak_print|ambiguous_print_gradient"):
                register(texture, texture)
        repeating = np.tile(painting(12)[:6, :6], (16, 16))
        with self.assertRaisesRegex(Refusal, "no_unique_peak|repeated_print"):
            register(repeating, repeating)
        with self.assertRaisesRegex(Refusal, "warp_reflection"):
            project(np.diag([-1., 1., 1.]), SITES)

    def test_direct_cycle_and_wrong_wall(self):
        graph, status = rendered_graph(ZERO)
        self.assertEqual(status, dict(accepted=3, roof_excluded=3))
        ab, bc, ac = [graph[pair].walls for pair in ((0,1), (1,2), (0,2))]
        verify_cycle(ab, bc, ac)
        with self.assertRaisesRegex(Refusal, "no_common_wall"):
            verify_cycle(ab, bc, (replace(ac[0], first=ROOF),))
        with self.assertRaisesRegex(Refusal, "extra_unclosed_wall"):
            verify_cycle(ab, bc, ac + (replace(ac[0], first=ROOF),))
        shift = np.array([[1., 0., 4.], [0., 1., 0.], [0., 0., 1.]])
        with self.assertRaisesRegex(Refusal, "unclosed_pixel_cycle"):
            verify_cycle(ab, bc, (replace(ac[0], matrix=shift @ ac[0].matrix),))
        self.assertEqual(compare(graph)["arms"]["offset"]["decisions"], {"no_held_gain":3})

    def test_full_pixels_native_q6_and_held_rotations(self):
        graph, _ = rendered_graph((.23, 0.))
        offset = compare(graph)["arms"]["offset"]
        self.assertEqual(offset["decisions"], {"improved":3})
        self.assertEqual(offset["all_improved_and_parameters_repeat"], 1)
        for edge in graph.values():
            beta, _ = train(edge.patches, "offset")
            self.assertLess(abs(beta[0]-.23), .06109)
        # The same images can improve held transfer even when the estimated
        # field differs too much across poses to identify reusable parameters.
        graph, _ = rendered_graph((.20, .35))
        field = compare(graph)["arms"]["field"]
        self.assertEqual(field["all_three_rotations_improved"], 1)
        self.assertEqual(field["all_improved_and_parameters_repeat"], 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
