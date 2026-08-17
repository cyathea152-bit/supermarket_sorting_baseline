"""Transport-neutral perception contracts for M3."""

from core.perception.aruco import ArucoDetector, MarkerObservation
from core.perception.detection import BoundingBox, Detection
from core.perception.object_pose import (
    CameraIntrinsics,
    ObjectPose,
    ObjectPoseEstimator,
    PoseEstimateResult,
)
from core.perception.detector import ProductDetector, YoloProductDetector, detections_from_records
from core.perception.support import PerceptionSupportMatrix, ProductSupport, inspect_public_models

__all__ = [
    "ArucoDetector",
    "BoundingBox",
    "CameraIntrinsics",
    "Detection",
    "MarkerObservation",
    "ObjectPose",
    "ObjectPoseEstimator",
    "PoseEstimateResult",
    "ProductDetector",
    "YoloProductDetector",
    "detections_from_records",
    "PerceptionSupportMatrix",
    "ProductSupport",
    "inspect_public_models",
]
