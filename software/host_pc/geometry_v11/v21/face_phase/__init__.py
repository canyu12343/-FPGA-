"""Independent binocular photometric face-residual evidence for OmniStereo V21.

Entry point:
    from geometry_v11.v21.face_phase import observe

Pure geometric-photometric numerical method. Does not perform full-image stereo
matching, does not replace FPGA Q6, and outputs neither absolute dimensions nor
release/publish authority.
"""

from .observe import observe
from .types import FACE_DEFS, FaceObservation, FacePhaseConfig, PatchObservation

__all__ = [
    "observe",
    "FaceObservation",
    "PatchObservation",
    "FacePhaseConfig",
    "FACE_DEFS",
]
