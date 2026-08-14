#!/usr/bin/env python3
"""YOLO backend used by the participant baseline."""

from pathlib import Path
import warnings

import numpy as np


class YoloBackend:
    def __init__(self, weights: Path, confidence: float = 0.65, device: str = "auto"):
        self.confidence = confidence
        self.model = None
        self.device = device

        weights = Path(weights)
        if not weights.is_file():
            raise FileNotFoundError(f"YOLO weights not found: {weights}")

        import torch
        from ultralytics import YOLO

        selected_device = self._select_device(torch, device)
        original_load = torch.load

        def compatible_load(*args, **kwargs):
            kwargs.setdefault("weights_only", False)
            return original_load(*args, **kwargs)

        torch.load = compatible_load
        try:
            self.model = YOLO(str(weights)).to(selected_device)
            self.model.model.eval()
            self.class_names = self._normalise_class_names(self.model.names)
        finally:
            torch.load = original_load

        print(
            f"[YoloBackend] loaded {weights} on {selected_device}; "
            f"classes={self.class_names}"
        )

    @classmethod
    def load_class_names(cls, weights: Path) -> dict[int, str]:
        """Load only model metadata for consumers that do not run inference."""
        weights = Path(weights)
        if not weights.is_file():
            raise FileNotFoundError(f"YOLO weights not found: {weights}")
        import torch
        from ultralytics import YOLO

        original_load = torch.load

        def compatible_load(*args, **kwargs):
            kwargs.setdefault("weights_only", False)
            return original_load(*args, **kwargs)

        torch.load = compatible_load
        try:
            names = cls._normalise_class_names(YOLO(str(weights)).names)
        finally:
            torch.load = original_load
        return names

    @staticmethod
    def _normalise_class_names(names) -> dict[int, str]:
        """Return Ultralytics model names as an integer-keyed mapping."""
        if isinstance(names, dict):
            try:
                normalised = {int(class_id): str(name) for class_id, name in names.items()}
            except (TypeError, ValueError) as exc:
                raise ValueError(f"Invalid YOLO model.names mapping: {names!r}") from exc
        elif isinstance(names, (list, tuple)):
            normalised = {class_id: str(name) for class_id, name in enumerate(names)}
        else:
            raise TypeError(
                "YOLO model.names must be a dict, list, or tuple; "
                f"got {type(names).__name__}"
            )

        if not normalised:
            raise ValueError("YOLO model contains no class names")
        return normalised

    @staticmethod
    def _select_device(torch, requested: str):
        requested = requested.lower()
        if requested not in {"auto", "cpu", "cuda"}:
            raise ValueError("YOLO device must be auto, cpu, or cuda")
        if requested == "cpu":
            return torch.device("cpu")
        if not torch.cuda.is_available():
            if requested == "cuda":
                raise RuntimeError("CUDA was requested but is unavailable")
            print("[YoloBackend] CUDA unavailable; using CPU")
            return torch.device("cpu")

        major, minor = torch.cuda.get_device_capability(0)
        capability = major * 10 + minor
        supported = [
            int(arch[3:])
            for arch in torch.cuda.get_arch_list()
            if arch.startswith("sm_")
        ]
        compatible = any(
            arch // 10 == major and arch % 10 <= minor for arch in supported
        )
        if compatible:
            return torch.device("cuda:0")
        if requested == "cuda":
            raise RuntimeError(
                f"GPU sm_{capability} is unsupported by this PyTorch build: {supported}"
            )
        print(
            f"[YoloBackend] GPU sm_{capability} is unsupported by this PyTorch "
            f"build ({supported}); using CPU"
        )
        return torch.device("cpu")

    def detect(self, rgb: np.ndarray) -> list[dict]:
        results = self.model(rgb, verbose=False)[0]
        detections = []
        for box in results.boxes:
            confidence = float(box.conf.item())
            if confidence < self.confidence:
                continue
            class_id = int(box.cls.item())
            class_name = self.class_names.get(class_id)
            if class_name is None:
                warnings.warn(
                    f"Skipping YOLO detection with unknown class id {class_id}; "
                    f"model.names={self.class_names}",
                    RuntimeWarning,
                    stacklevel=2,
                )
                continue
            x0, y0, x1, y1 = map(int, box.xyxy[0].cpu().numpy())
            detections.append(
                {
                    "class_id": class_id,
                    "class_name": class_name,
                    # Preserve the original key for existing ROS consumers.
                    "class": class_name,
                    "x": (x0 + x1) // 2,
                    "y": (y0 + y1) // 2,
                    "w": x1 - x0,
                    "h": y1 - y0,
                    "xyxy": (x0, y0, x1, y1),
                    "conf": confidence,
                }
            )
        return detections
