"""OmniStereo V21 standalone Next-Best-View advisory module.

Pure Python + NumPy, zero external package or parent-package runtime coupling.
Advisory only: recommends a signed relative turn angle, reposition, stop, or
reject without ever authorizing real measurements.
"""

from .contracts import (
    ROTATION_CONVENTION,
    BoxModel,
    CameraModel,
    ContractError,
    HistoryView,
    PlannerConfig,
    advisory_flags,
    parse_box_input,
    parse_config,
    parse_corners_to_box,
    validate_camera,
)
from .geometry import (
    FACE_NAMES,
    FaceVisibility,
    PoseSafety,
    evaluate_pose_safety,
    inspect_all_faces,
    inspect_face,
    project_stereo,
    rotate_box,
)
from .observability import (
    ObservabilitySummary,
    summarize_information,
    view_effective_information,
)
from .planner import NextViewPlanner, propose

__all__ = [
    "ROTATION_CONVENTION",
    "FACE_NAMES",
    "BoxModel",
    "CameraModel",
    "ContractError",
    "HistoryView",
    "PlannerConfig",
    "FaceVisibility",
    "PoseSafety",
    "ObservabilitySummary",
    "NextViewPlanner",
    "advisory_flags",
    "validate_camera",
    "parse_box_input",
    "parse_corners_to_box",
    "parse_config",
    "rotate_box",
    "project_stereo",
    "evaluate_pose_safety",
    "inspect_face",
    "inspect_all_faces",
    "view_effective_information",
    "summarize_information",
    "propose",
]
