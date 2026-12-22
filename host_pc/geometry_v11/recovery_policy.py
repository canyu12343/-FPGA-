"""Geometry-only second opinions. A changed support cannot overrule an existing model."""
import numpy as np

POLICIES=("native","rescue","unlocated","sensitive","two_checks")


def allowed(primary,mode):
    if mode not in POLICIES:raise ValueError("policy")
    if primary.get("box") or mode=="native":return False
    if primary.get("reason")=="no_supported_fit":return True
    if mode in ("unlocated","sensitive") and primary.get("reason")=="no_position":return True
    return mode=="sensitive" and primary.get("reason")=="unverified_seed"


def checked(result):
    if not result.get("box"):return False
    proof=result.get("depth_proof")
    return bool(proof and 4<=proof["cells"]<=9 and proof["trusted"]>=proof["agree"]>0
                and np.isfinite(proof["median_px"]))


def decide(primary,get_result,mode):
    if not allowed(primary,mode):return primary,"native"
    new=get_result("quality")
    if not checked(new):return primary,"native"
    if mode=="two_checks":
        # Agreement is only a stability test. The two views share Q6 and cannot
        # serve as independent ground truth.
        test=get_result("nearby")
        if not checked(test):return primary,"native"
        x,y=(np.array(a["box"]["dims"]) for a in (new,test))
        if np.max(abs(np.log(x/y)))>np.log(1.02):return primary,"native"
    return new,"quality"
