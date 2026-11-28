"""Pure-Python tests for the live TRT evidence contract; no ROS/GPU required."""
import unittest
from b54_verify_runtime import valid_record, metric, full_name, publisher_identity_ok

class RuntimeAuditTest(unittest.TestCase):
    def setUp(self):
        self.path = "/tmp/model.engine"
        self.record = dict(backend="TensorRT", gpu_verified="true", error="false",
                           session="test-session", stage="detect", preview_only="true",
                           engine_path=self.path, gpu_count="2", gpu_ms="1.4")

    def test_success(self):
        self.assertTrue(valid_record(self.record, self.path))

    def test_wrong_backend_or_missing_gpu_evidence(self):
        for key, value in (("backend", "CPU"), ("gpu_verified", "false"),
                           ("gpu_count", "0"), ("gpu_ms", "nan"), ("gpu_ms", "0"),
                           ("session", ""), ("stage", "geometry"), ("error", "true"),
                           ("engine_path", "/tmp/other.engine")):
            with self.subTest(key=key):
                self.assertFalse(valid_record(dict(self.record, **{key: value}), self.path))

    def test_publisher_discovery_identity(self):
        expected = "/br_tensorrt_box_pipeline"
        unknown = "_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_"
        self.assertTrue(publisher_identity_ok({b"a": {unknown, expected}}, expected))
        self.assertTrue(publisher_identity_ok({b"a": {expected}}, expected))
        self.assertFalse(publisher_identity_ok({b"a": {unknown}}, expected))
        self.assertFalse(publisher_identity_ok({b"a": {expected, "/other"}}, expected))
        self.assertFalse(publisher_identity_ok({b"a": {expected}, b"b": {unknown}}, expected))
        self.assertFalse(publisher_identity_ok({b"a": {expected}, b"b": {expected}}, expected))
        self.assertFalse(publisher_identity_ok({}, expected))

    def test_metrics_and_names(self):
        self.assertEqual(metric([{"x":"1"}, {"x":"2"}, {"x":"nan"}], "x"), "1.50/2.00")
        self.assertEqual(metric([], "x"), "--")
        self.assertEqual(full_name("node", "/"), "/node")
        self.assertEqual(full_name("node", "/br"), "/br/node")

if __name__ == "__main__":
    unittest.main()
