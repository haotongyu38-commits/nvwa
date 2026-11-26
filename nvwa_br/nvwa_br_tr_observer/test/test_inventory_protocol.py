import itertools
import unittest

from nvwa_br_tr_observer.inventory_protocol import (
    InventoryConsensus, decode_inventory_id, encode_inventory_id,
)


def payload(tag_id=121, stamp=1_000_000_000, *, camera="wrist",
            frame="wrist_optical", family="tag36h11", reason="NATIVE_PIXEL_DIAGNOSTIC",
            duplicates=None, records=None, width=640, height=480):
    if records is None:
        records = [dict(family=family, id=tag_id,
                        corners=[[100, 100], [140, 100], [140, 140], [100, 140]],
                        center=[120, 120], hamming=None, decision_margin=None)]
    return dict(diagnostic_only=True, camera_id=camera, frame_id=frame,
                stamp_ns=stamp, reason=reason, records=records,
                duplicates=[] if duplicates is None else duplicates,
                image_width=width, image_height=height)


class InventoryIdTests(unittest.TestCase):
    def test_all_twenty_capacity_states_round_trip(self):
        values = set()
        for r, b, t in itertools.product(range(4), repeat=3):
            if r + b + t <= 3:
                tag = encode_inventory_id(r, b, t)
                self.assertEqual(decode_inventory_id(tag), (r, b, t))
                values.add(tag)
        self.assertEqual(len(values), 20)
        self.assertEqual(decode_inventory_id(100), (0, 0, 0))
        self.assertEqual(decode_inventory_id(121), (1, 1, 1))

    def test_reserved_invalid_and_out_of_range(self):
        for tag in range(100, 164):
            counts = ((tag - 100) // 16, ((tag - 100) // 4) % 4,
                      (tag - 100) % 4)
            if sum(counts) > 3:
                with self.assertRaises(ValueError):
                    decode_inventory_id(tag)
        for tag in (-1, 99, 164, 100.0, True):
            with self.assertRaises(ValueError):
                decode_inventory_id(tag)
        for counts in ((4, 0, 0), (0, -1, 0), (1, 1, 2), (True, 0, 0)):
            with self.assertRaises(ValueError):
                encode_inventory_id(*counts)


class InventoryConsensusTests(unittest.TestCase):
    def setUp(self):
        self.core = InventoryConsensus("wrist", "wrist_optical", 640, 480)

    def feed(self, stamp, tag=121, **kwargs):
        return self.core.observe(payload(tag, stamp, **kwargs), stamp + 5_000_000)

    def test_requires_three_frames_and_one_hundred_ms(self):
        a = self.feed(1_000_000_000)
        b = self.feed(1_050_000_000)
        self.assertFalse(a.valid)
        self.assertFalse(b.valid)
        c = self.feed(1_100_000_000)
        self.assertTrue(c.valid)
        self.assertEqual((c.red_count, c.blue_count, c.top_count), (1, 1, 1))
        self.assertEqual(c.total_count, 3)
        self.assertEqual(c.reason, "STABLE_INVENTORY_LABEL")

    def test_missing_frame_resets_consensus(self):
        self.feed(1_000_000_000)
        self.feed(1_050_000_000, reason="NO_TAG", records=[])
        state = self.feed(1_100_000_000)
        self.assertFalse(state.valid)
        self.assertEqual(state.confirmations, 1)

    def test_id_change_restarts_consensus(self):
        self.feed(1_000_000_000, tag=121)
        self.feed(1_050_000_000, tag=120)
        state = self.feed(1_100_000_000, tag=120)
        self.assertFalse(state.valid)
        self.assertEqual(state.confirmations, 2)

    def test_gap_restarts_consensus(self):
        self.feed(1_000_000_000)
        state = self.feed(1_250_000_000)
        self.assertFalse(state.valid)
        self.assertEqual(state.confirmations, 1)

    def test_expiry_becomes_unknown(self):
        self.feed(1_000_000_000)
        self.feed(1_050_000_000)
        self.feed(1_100_000_000)
        state = self.core.current(1_400_000_000)
        self.assertFalse(state.valid)
        self.assertEqual(state.reason, "EXPIRED")

    def test_reject_wrong_source_duplicate_and_multiple_tags(self):
        cases = [
            dict(camera="other"),
            dict(frame="other_optical"),
            dict(family="tag16h5"),
            dict(duplicates=[121]),
            dict(records=[]),
            dict(records=[
                payload(121)["records"][0], payload(120)["records"][0]
            ]),
            dict(width=320),
        ]
        for i, case in enumerate(cases):
            with self.subTest(case=case):
                core = InventoryConsensus("wrist", "wrist_optical", 640, 480)
                state = core.observe(payload(stamp=1_000_000_000, **case),
                                     1_005_000_000)
                self.assertFalse(state.valid)

    def test_bad_geometry_and_bad_capacity_rejected(self):
        bad_quads = [
            [[100, 100], [140, 140], [100, 140], [140, 100]],
            [[100, 100], [101, 100], [101, 101], [100, 101]],
            [[-1, 100], [140, 100], [140, 140], [-1, 140]],
            [[100, 100], [140, 100], [140, float("nan")], [100, 140]],
        ]
        for i, corners in enumerate(bad_quads):
            stamp = 1_000_000_000 + i * 50_000_000
            record = payload()["records"][0].copy()
            record["corners"] = corners
            state = self.core.observe(payload(stamp=stamp, records=[record]),
                                      stamp + 5_000_000)
            self.assertFalse(state.valid)
        state = self.core.observe(payload(tag_id=163, stamp=1_250_000_000),
                                  1_255_000_000)
        self.assertEqual(state.reason, "INVENTORY_CAPACITY_EXCEEDED")
        self.assertFalse(state.valid)

    def test_replay_and_clock_reversal_fail_closed(self):
        self.feed(1_000_000_000)
        state = self.feed(1_000_000_000)
        self.assertFalse(state.valid)
        self.assertEqual(state.reason, "REPLAY_OR_CLOCK_RESET")
        state = self.core.current(900_000_000)
        self.assertFalse(state.valid)
        self.assertEqual(state.reason, "CLOCK_REVERSED")


if __name__ == "__main__":
    unittest.main()
