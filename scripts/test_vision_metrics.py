import unittest
from vision_metrics import StreamStats, summary


class Tests(unittest.TestCase):
    def test_unique_acquisition(self):
        s = StreamStats(3)
        self.assertTrue(s.add("a", 1000000, 2000000, 1))
        self.assertFalse(s.add("a", 1000000, 3000000, 1))
        self.assertTrue(s.add("b", 1000000, 3000000, 1))
        self.assertFalse(s.add("b", 0, 3000000, 1))
        self.assertFalse(s.add("b", 4000000, 3000000, 1))
        r = s.report(2)
        self.assertEqual(r["unique_acquisitions_per_s"], 1)
        self.assertEqual(r["duplicate_acquisition_messages"], 1)
        self.assertEqual(r["invalid_or_future_stamp_messages"], 2)
        self.assertEqual(r["first_output_age_ms_retained"]["max"], 2)

    def test_bound_and_percentile(self):
        s = StreamStats(2)
        for i in range(1, 4):
            s.add("a", i, 1000000+i, i)
        self.assertEqual(s.report(1)["evicted_samples"], 1)
        self.assertEqual(s.report(1)["unique_acquisitions"], 3)
        self.assertEqual(summary(range(1, 21))["p95"], 19)
        self.assertIsNone(summary([]))


if __name__ == "__main__":
    unittest.main()
