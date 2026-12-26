"""Static observability illustration on the public 46 mm analytic body only.

No replay, calibration file, label read, estimate, or parameter search. Change
the rear edge position holding the visible front fixed. Compare two projected
edge centres and the corresponding raw rectified disparity displacement.
"""
from math import cos, isclose, radians, sin, sqrt


def project(depth, width, yaw, step, *, fx, fy, baseline, elevation, height):
    """Place the nominal box on axis, then extend it away from the front."""
    s = (elevation - .5*height) / depth
    c = sqrt(1. - s*s)
    x, y, z = -sin(yaw), -s*cos(yaw), c*cos(yaw)

    def image(offset):
        # X=0 at the midpoint between optical centres, Y grows downward.
        u = fx * (offset*x) / (depth - .5*height*s + offset*z)
        v = fy * (-.5*height*c + offset*y) / (depth - .5*height*s + offset*z)
        d = fx * baseline / (depth - .5*height*s + offset*z)
        return u, v, d

    _, v0, _ = image(-.5*width)
    u1, v1, d1 = image(.5*width)
    u2, v2, d2 = image(.5*width + step)
    if yaw == 0.:
        near = depth - .5*height*s - .5*width*c
        far = near + width*c
        k = fy * (elevation-height)
        # The pitch rotation cancels out of the numerator of the finite
        # difference, but it must remain in both projected depths.
        if not (isclose(v0-v1, k*width/(near*far), abs_tol=1.e-10)
                and isclose(v1-v2, k*step/(far*(far+step*c)), abs_tol=1.e-10)):
            raise ArithmeticError("inconsistent projected top edges")
    return abs(v1-v0), abs(v2-v1), abs(u2-u1), abs(d2-d1)*64.


def main():
    body = dict(fx=623., fy=623., baseline=30.4, elevation=345., height=166.)
    width = 46.
    print("depth_mm  top_px  change_v_px  change_d_Q6_codes  yaw32_change_u_px")
    for distance, limit in [(500, .01), (1000, .015), (2000, .02), (3000, .03)]:
        top, vertical, _, codes = project(distance, width, 0., width*limit, **body)
        _, _, horizontal, _ = project(distance, width, radians(32.), width*limit, **body)
        print(f"{distance:8d}  {top:6.3f}  {vertical:11.4f}  {codes:17.4f}  {horizontal:17.4f}")


if __name__ == "__main__":
    main()
