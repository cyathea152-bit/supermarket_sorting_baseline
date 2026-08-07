"""Transport-neutral perception contracts for M3."""

from core.perception.aruco import ArucoDetector, MarkerObservation
from core.perception.detection import BoundingBox, Detection
from core.perception.object_pose import (
    CameraIntrinsics,
    ObjectPose,
    ObjectPoseEstimator,
    PoseEstimateResult,
)

__all__ = [
    "ArucoDetector",
    "BoundingBox",
    "CameraIntrinsics",
    "Detection",
    "MarkerObservation",
    "ObjectPose",
    "ObjectPoseEstimator",
    "PoseEstimateResult",
]
