"""Multi-product detector abstraction above the M3 Detection contract."""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from pathlib import Path
from typing import Any, Iterable

from core.perception.detection import BoundingBox, Detection


class ProductDetector(ABC):
    """One stable interface for single- or multi-model product detectors."""

    @abstractmethod
    def detect(
        self, image: Any, *, timestamp: float, camera_frame: str
    ) -> tuple[Detection, ...]:
        raise NotImplementedError


class YoloProductDetector(ProductDetector):
    """Adapt the existing loaded YOLO backend to validated Detection objects."""

    def __init__(
        self,
        weights: str | Path,
        *,
        confidence: float = 0.65,
        device: str = "auto",
        source: str = "yolo",
    ) -> None:
        if not math.isfinite(confidence) or not 0.0 <= confidence <= 1.0:
            raise ValueError("confidence must be finite and in [0, 1]")
        if not isinstance(source, str) or not source.strip():
            raise ValueError("source must be a non-empty string")
        self.weights = Path(weights)
        self.confidence = float(confidence)
        self.source = source
        # Importing/loading happens once in the constructor, never per frame.
        from perception.yolo_backend import YoloBackend

        self._backend = YoloBackend(
            self.weights, confidence=self.confidence, device=device
        )

    def detect(
        self, image: Any, *, timestamp: float, camera_frame: str
    ) -> tuple[Detection, ...]:
        if not math.isfinite(timestamp) or timestamp < 0.0:
            raise ValueError("timestamp must be finite and non-negative")
        if not isinstance(camera_frame, str) or not camera_frame.strip():
            raise ValueError("camera_frame must be a non-empty string")
        detections: list[Detection] = []
        for raw in self._backend.detect(image):
            x = float(raw["x"])
            y = float(raw["y"])
            width = float(raw["w"])
            height = float(raw["h"])
            bbox = BoundingBox(
                max(0.0, x - width / 2.0),
                max(0.0, y - height / 2.0),
                max(0.0, x - width / 2.0) + width,
                max(0.0, y - height / 2.0) + height,
            )
            detections.append(
                Detection(
                    class_name=str(raw["class"]),
                    confidence=float(raw.get("conf", 0.0)),
                    bbox=bbox,
                    timestamp=timestamp,
                    camera_frame=camera_frame,
                    source=self.source,
                )
            )
        return tuple(detections)


def detections_from_records(
    records: Iterable[dict[str, Any]],
    *,
    timestamp: float,
    camera_frame: str,
    source: str = "detector",
) -> tuple[Detection, ...]:
    """Convert deterministic backend records without loading a model."""

    if not math.isfinite(timestamp) or timestamp < 0.0:
        raise ValueError("timestamp must be finite and non-negative")
    output: list[Detection] = []
    for record in records:
        x = float(record["x"])
        y = float(record["y"])
        width = float(record["w"])
        height = float(record["h"])
        output.append(
            Detection(
                class_name=str(record["class"]),
                confidence=float(record.get("conf", 0.0)),
                bbox=BoundingBox(x, y, x + width, y + height),
                timestamp=timestamp,
                camera_frame=camera_frame,
                source=source,
            )
        )
    return tuple(output)
