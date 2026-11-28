"""Pure-Python tests for the live TRT evidence contract; no ROS/GPU required."""
import unittest
from b54_verify_runtime import valid_record, metric, full_name, publisher_identity_ok, rejection_reason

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

    def test_rejection_categories(self):
        for key, value, reason in (
                ("error", "true", "runtime_error"),
                ("backend", "CPU", "backend_mismatch"),
                ("session", "", "missing_session"),
                ("engine_path", "/wrong.engine", "engine_mismatch"),
                ("gpu_verified", "false", "gpu_not_verified"),
                ("gpu_count", "0", "invalid_gpu_count"),
                ("gpu_ms", "nan", "invalid_gpu_timing"),
                ("gpu_ms", "0", "invalid_gpu_timing")):
            with self.subTest(key=key):
                self.assertEqual(rejection_reason(dict(self.record, **{key:value}), self.path), reason)
        self.assertIsNone(rejection_reason(self.record, self.path))

    def test_admission_skip_is_not_gpu_success_or_integrity_error(self):
        skip = dict(self.record, error="true", gpu_verified="false",
                    error_code="GPU_ADMISSION_TIMEOUT", gpu_count="0", gpu_ms="0")
        self.assertEqual(rejection_reason(skip, self.path), "admission_skip")
        self.assertFalse(valid_record(skip, self.path))
        self.assertEqual(rejection_reason(dict(skip, backend="CPU"), self.path), "backend_mismatch")
        self.assertEqual(rejection_reason(dict(skip, engine_path="/wrong.engine"), self.path), "engine_mismatch")
        self.assertEqual(rejection_reason(dict(skip, gpu_verified="true"), self.path), "runtime_error")
        self.assertEqual(rejection_reason(dict(skip, error_code="INFERENCE_ERROR"), self.path), "runtime_error")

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
