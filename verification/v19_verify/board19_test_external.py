"""Exercise per-pad arithmetic with artificial margins, in memory only."""
import argparse
from copy import deepcopy
import json

import board19_external as timing
from board19_pins import check, raw, sha


def exercise(route):
    data = timing.form(route)
    ref = b"artificial test vector, not a measurement"
    data.update(source_sha256=sha(ref),reviewed_all_corners=True)
    for name,pin in data["pins"].items():
        available = route["dvp"][name]
        pin.update(before=available["setup_ps"]+101,after=available["hold_ps"]+101,uncertainty=100)
    result = timing.limits(route,data,ref)
    check(result["sufficient_given_inputs"] and result["external_pass"] is None and not result["applied"],
          "positive boundary or qualification scope changed")
    for name,margin in result["per_pin"].items():
        check(margin["setup_remaining_ps"]==margin["hold_remaining_ps"]==1,
              "incorrect positive boundary")
        for key in ("before","after"):
            altered = deepcopy(data)
            for _ in range(2):
                altered["pins"][name][key] -= 1
                check(not timing.limits(route,altered,ref)["sufficient_given_inputs"],
                      "zero or negative time margin accepted")
    broken = (
        lambda a:a.update(reviewed_all_corners=False),
        lambda a:a["pins"].pop(next(iter(a["pins"]))),
        lambda a:a["pins"]["cam1_href"].update(uncertainty=0),
        lambda a:a["pins"]["cam1_href"].update(uncertainty=-10),
        lambda a:a["pins"]["cam1_href"].update(uncertainty=0.2),
        lambda a:a["pins"]["cam1_href"].update(clock="cam2_pclk"),
        lambda a:a["pins"]["cam1_href"].update(before=12755),
        lambda a:a.update(source_sha256="0"*64),
        lambda a:a.update(time_unit="ns"),
        lambda a:a.update(edge="falling"),
        lambda a:a.update(bit_sha256="0"*64),
    )
    for fn in broken:
        altered = deepcopy(data)
        fn(altered)
        try:
            timing.limits(route,altered,ref)
        except (RuntimeError,AssertionError,ValueError):
            continue
        raise AssertionError("incomplete timing record accepted")
    print("PASS artificial +1 ps, rejected",len(data["pins"])*4,"nonpositive margins and",
          len(broken),"invalid inputs. No measured data or physical pass.")


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    opt = p.parse_args()
    d = timing.bus.staged(opt.run)
    base = timing.OUT/("board19_external_"+d.name)
    route = json.loads(raw(base/"route.json"))
    check(route["run"]==d.name and route["checker"]==sha(raw(timing.Path(timing.__file__))),
          "wrong report or reader")
    exercise(route)
