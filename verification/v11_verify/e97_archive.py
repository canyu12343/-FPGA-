"""Exact source pairs for the read-only, pre-move E97 development report.

Each tuple binds both complete filename -> SHA256 maps. Paths, added files,
line endings and content are significant. The audited differences in 188bc52
are 12 path edits and two V9 line endings. No differences are permitted in
the runtime, binaries, field records, seals or any other provenance fields.
Only studio_history selects this mode, after it verifies the report digest.
"""
from hashlib import sha256
import json


SCRIPTS = ("b5667ae0cb205daf65de545a1e1e29961311d8b7f6db7caa5d2b65d396acaa33",
           "1f475b39ff87d6d28c14895019e82e23ab008a2ece695281d54b4f2e8730b868")
BASELINE = ("e50dbaa93162ac66189b50062fafc5fd8f1a81439385f18b6ff8668c6da75cbd",
            "32ba8da753f43ed535e74c994bc9ef8d5e68debb0c672f0015cddd04e7e7a102")
LAB = ("d08165419fe912952d3b321192734b6e68b09b8225601d2ef03bd080b2b5f810",
       "136130d4637139858788e7e4832948b7caf7e342d7bcc80c1cfb8a2bc3a83144")
# field_lab_score.py now accepts the explicit read-only mode.
SCORER = ("cfd40a05fb8d9abd25b7f6bb6f78ac01410d3a4ae5c7d819d7cf3422be0ca087",
          "30c989903cf085e0e113008a8d8db054bef5db8e5c1d0c3a74199df606a0d8c9")


def digest(mapping):
    return sha256(json.dumps(mapping, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def _same_except(a, b, *keys):
    return (a.keys() == b.keys() and all(k in a for k in keys)
            and all(a[k] == b[k] for k in a.keys() - set(keys)))


def same_core(recorded, current):
    return (_same_except(recorded, current, "scripts", "baseline")
            and (digest(recorded["scripts"]), digest(current["scripts"])) == SCRIPTS
            and (digest(recorded["baseline"]), digest(current["baseline"])) == BASELINE)


def same_lab(recorded, current):
    return (_same_except(recorded, current, "lab", "core")
            and (digest(recorded["lab"]), digest(current["lab"])) == LAB
            and same_core(recorded["core"], current["core"]))


def same_inputs(recorded, current):
    return (_same_except(recorded, current, "scoring_sha")
            and (recorded["scoring_sha"], current["scoring_sha"]) == SCORER)
