"""Exercise the sealed Guard42 DVP reader using synthetic windows in memory.

A negative package setup requirement is legal. The input form still needs a
strictly positive stable time after subtracting uncertainty on either side.
This check does not generate a measurement, update a receipt or run a toolchain.
"""
import argparse
from copy import deepcopy
import json

import board19_external as timing
import board19_osr2_guard_support as guard
from board19_pins import OUT, check, raw, sha


def load_route(name):
    project = guard.pins.run_path(name)
    # The binding only changes imports and ROOT in the timing reader. Verify
    # the complete binding, then call the same unmodified form and limits.
    guard.support(project)
    reader = guard.pins.location(project, "support") / "guard42_board19_external.py"
    folder = OUT / ("board19_external_" + name)
    blob = raw(folder / "route.json")
    route = json.loads(blob)
    receipt = raw(guard.home(project) / "qualification.json")
    gate = json.loads(receipt)
    check(route["run"] == gate["run"] == name and route["qualification"] == sha(receipt)
          and route["checker"] == sha(raw(reader))
          and route["bit_sha256"] == gate["sha"] == sha(raw(project / timing.one.BIT))
          and gate["guard42"]["route_script"] == sha(raw(guard.HERE / "route_osr2_guard.ps1"))
          and gate["sta"]["internal_pass"] is True and gate["external_pass"] is None
          and route["external_pass"] is None and route["physical_measurement"] is False,
          "wrong checker, Gate receipt, bitstream or qualification scope")
    check(raw(folder / "template.json") == timing.dump(timing.form(route)),
          "saved template does not match route")
    report = timing.one.REPORT
    rtr = raw(project / report)
    check(sha(rtr) == gate["sta"]["hashes"][report.as_posix()], "changed PDS report")
    rows = timing.sta.rows(rtr.decode("utf8", errors="replace"), "Input Ports Setup/Hold")
    expected = {}
    balls = timing.package(project, gate["sta"])
    for eye, pins in timing.sta.DVP.items():
        corners = {c: timing.sta.camera(rows, eye, c)["per_port"] for c in timing.sta.CORNERS}
        for pin in pins:
            pair = {c: values[pin] for c, values in corners.items()}
            expected[pin] = dict(ball=balls[pin], clock=eye + "_pclk", corners=pair,
                                 setup_ps=max(v["setup_ps"] for v in pair.values()),
                                 hold_ps=max(v["hold_ps"] for v in pair.values()))
    check(route["dvp"] == expected and len(expected) == 20 and route["period_ps"] == 12755,
          "signed package requirements differ from routed report")
    return route, sha(blob)


def exercise(route):
    ref = b"Guard42 artificial DVP boundary vector"
    data = timing.form(route)
    data.update(source_sha256=sha(ref), reviewed_all_corners=True)
    sides = (("before", "setup_ps", "setup_remaining_ps"),
             ("after", "hold_ps", "hold_remaining_ps"))
    uncertainty = 100
    rejections = 0
    for name, pin in data["pins"].items():
        pin["uncertainty"] = uncertainty
        for key, requirement, _ in sides:
            # Only the artificial window has a floor. Never clamp the STA
            # requirement or the expected margin used for the comparison.
            pin[key] = uncertainty + max(1, route["dvp"][name][requirement] + 1)

    def rejected(vector, reason):
        nonlocal rejections
        try:
            timing.limits(route, vector, ref)
        except ValueError as error:
            check(str(error) == reason, "unrelated rejection: " + str(error))
            rejections += 1
            return
        raise AssertionError("accepted malformed vector: " + reason)

    def evaluate(vector, sufficient):
        result = timing.limits(route, vector, ref)
        check(result["external_pass"] is None and result["applied"] is False
              and result["sufficient_given_inputs"] is sufficient
              and result["checked_source_sha256"] == sha(ref), "incorrect decision or scope")
        for name, pin in vector["pins"].items():
            pre = pin["before"] - pin["uncertainty"]
            post = pin["after"] - pin["uncertainty"]
            need = route["dvp"][name]
            check(result["per_pin"][name] == dict(
                input_min_ps=post, input_max_ps=route["period_ps"] - pre,
                setup_remaining_ps=pre - need["setup_ps"], hold_remaining_ps=post - need["hold_ps"]),
                "incorrect signed arithmetic at " + name)
        return result["per_pin"]

    margins = evaluate(data, True)
    insufficient = invalid = 0
    floors = {}
    for name, pin in data["pins"].items():
        for key, requirement, remaining in sides:
            required = route["dvp"][name][requirement]
            if required <= 0:
                floors[name + "." + key] = margins[name][remaining]
                check(margins[name][remaining] == 1 - required, "wrong minimum-window margin")
            else:
                check(margins[name][remaining] == 1, "incorrect +1 ps boundary")
            for delta in (1, 2):
                trial = deepcopy(data)
                trial["pins"][name][key] -= delta
                if pin[key] - delta <= uncertainty:
                    rejected(trial, "invalid stable window " + name)
                    invalid += 1
                else:
                    result = evaluate(trial, False)
                    check(result[name][remaining] == 1 - delta, "wrong boundary margin")
                    insufficient += 1
    check(insufficient + invalid == 80 and invalid == 2 * len(floors),
          "incomplete margin coverage")

    header = "wrong timing origin, units, route or trace"
    window = "invalid stable window cam1_href"
    for key, value in (("reviewed_all_corners", False), ("source_sha256", "0" * 64),
                       ("time_unit", "ns"), ("edge", "falling"), ("bit_sha256", "0" * 64)):
        rejected(dict(data, **{key: value}), header)
    missing = deepcopy(data)
    del missing["pins"]["cam1_href"]
    rejected(missing, "missing or unexpected DVP pin")
    for value in (0, -10, 0.2):
        trial = deepcopy(data)
        trial["pins"]["cam1_href"]["uncertainty"] = value
        rejected(trial, window)
    trial = deepcopy(data)
    trial["pins"]["cam1_href"]["clock"] = "cam2_pclk"
    rejected(trial, "mismatched pin or PCLK")
    trial = deepcopy(data)
    pin = trial["pins"]["cam1_href"]
    pin["before"] = route["period_ps"] - pin["after"]
    evaluate(trial, True)
    pin["before"] += 1
    rejected(trial, window)
    check(rejections - invalid == 11, "incomplete record validation")
    return dict(pins=len(margins), minimum_window_margins_ps=floors,
                insufficient_margins=insufficient, invalid_windows=invalid,
                invalid_records=rejections - invalid, external_pass=None, applied=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    args = parser.parse_args()
    route, digest = load_route(args.run)
    summary = exercise(route)
    check(sha(timing.dump(route)) == digest, "modified route during test")
    print(json.dumps(dict(run=args.run, route_sha256=digest, **summary), sort_keys=True))
