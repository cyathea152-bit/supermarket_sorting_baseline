import unittest
import warnings

import numpy as np

from perception.yolo_backend import YoloBackend


class Scalar:
    def __init__(self, value):
        self.value = value

    def item(self):
        return self.value


class Coordinates:
    def __init__(self, values):
        self.values = np.array([values])

    def __getitem__(self, index):
        return self

    def cpu(self):
        return self

    def numpy(self):
        return self.values[0]


class Box:
    def __init__(self, class_id, confidence=0.9):
        self.cls = Scalar(class_id)
        self.conf = Scalar(confidence)
        self.xyxy = Coordinates([10, 20, 30, 60])


class Result:
    def __init__(self, boxes):
        self.boxes = boxes


class FakeModel:
    def __init__(self, boxes):
        self.boxes = boxes

    def __call__(self, _rgb, verbose=False):
        assert verbose is False
        return [Result(self.boxes)]


class YoloBackendTests(unittest.TestCase):
    def backend(self, boxes):
        backend = YoloBackend.__new__(YoloBackend)
        backend.confidence = 0.65
        backend.class_names = {0: "kele", 7: "pingguo"}
        backend.model = FakeModel(boxes)
        return backend

    def test_normalises_dict_model_names(self):
        self.assertEqual(
            YoloBackend._normalise_class_names({"0": "kele", 7: "pingguo"}),
            {0: "kele", 7: "pingguo"},
        )

    def test_valid_class_id_uses_model_name(self):
        detections = self.backend([Box(7)]).detect(np.zeros((80, 80, 3)))

        self.assertEqual(len(detections), 1)
        self.assertEqual(detections[0]["class_id"], 7)
        self.assertEqual(detections[0]["class_name"], "pingguo")
        self.assertEqual(detections[0]["class"], "pingguo")

    def test_invalid_class_id_warns_and_is_skipped(self):
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            detections = self.backend([Box(99)]).detect(np.zeros((80, 80, 3)))

        self.assertEqual(detections, [])
        self.assertEqual(len(caught), 1)
        self.assertIn("unknown class id 99", str(caught[0].message))


if __name__ == "__main__":
    unittest.main()
