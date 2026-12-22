"""Analytic angle sweep and refusal cases for the no-background estimator."""
from test_field_corner import cube, reject, np, cv2, require
from geometry_v11 import field_face as face, field_lid as lid, measure as m


def solve(chart, frames, eyes):
    raw = face.elevated(frames, chart)
    solutions = []
    for plane in face.planes(chart, raw):
        try:
            solutions.extend(lid.hypotheses(chart, eyes, raw, plane))
        except m.NUMERIC:
            continue
    return lid.choose(solutions)


def run():
    cv2.setNumThreads(1)
    worst = 0.
    for angle in (52., 63., 71., 82., 90.):
        for z, dims, pitch in ((1100., (310., 205., 190.), 16.), (760., (250., 115., 180.), 23.)):
            chart, frames, eyes, _, vertices = cube(angle, dims, z, pitch, roll=-2.)
            box, report = solve(chart, frames, eyes)
            require(not box["accuracy_verified"], "unearned accuracy")
            require(0. < report["native"]["upper_coverage"] <= 1., "invalid coverage")
            worst = max(worst, float(np.max(abs(np.asarray(box["dims"])/dims-1.))))
            require(np.linalg.norm(np.array(box["xyz"])-vertices.mean(0)) < 2., "incorrect center")
    require(worst < .008, "analytic cuboid mismatch")
    print("PASS ten stereo projections, max dimension error %.3f%%" % (100.*worst))
    # A strong printed line that cuts through a measured lid is not a rear edge.
    chart, frames, eyes, _, vertices = cube(90., (310., 205., 190.), 1100., 16.)
    cloud = face.elevated(frames, chart)
    front = face.planes(chart, cloud)[0]
    z = 1100.
    valid = lid.Model(front, 450., 260., 260.*z/(z+205.))
    lid.overrun(chart, cloud, valid)
    false = lid.Model(front, 450., 260., 260.*z/(z+105.))
    reject(lambda: lid.overrun(chart, cloud, false), "lid_continues")
    reject(lambda: solve(chart, frames, [eyes[0], eyes[1]*0.]), "no_supported_rear")
    reject(lambda: lid.choose([(valid.box(chart), {"score":1.}),
                               (false.box(chart), {"score":.95})]), "competing_lid")
    for frame in frames[4:]:
        frame["conf"][:] = 0
    reject(lambda: solve(chart, frames, eyes), "no_stable_samples")
    print("PASS false rear stripe, right dropout, competing thickness and temporal rejection")


if __name__ == "__main__":
    run()
