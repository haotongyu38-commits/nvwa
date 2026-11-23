import unittest
from nvwa_common.interrupt import InterruptManager,Checkpoint

class TestInterruptQueue(unittest.TestCase):
    def test_two_repair_events_then_resume(self):
        m=InterruptManager()
        m.start(Checkpoint("tower_build",6,1))
        self.assertTrue(m.event("tower2-v3",2))
        self.assertTrue(m.event("tower3-v4",3))
        m.cancelled_and_stopped()
        self.assertEqual(m.task.target_id,2)
        m.repair_verified(8)
        self.assertEqual(m.mode,"REPAIR")
        self.assertEqual(m.task.target_id,3)
        m.repair_verified(9)
        self.assertEqual(m.mode,"RUNNING")
        self.assertEqual(m.task.target_id,6)
        self.assertEqual(m.task.world_version,9)
    def test_failed_repair_is_fault(self):
        m=InterruptManager()
        m.start(Checkpoint("ball_pick",1,1))
        m.event("event1",2)
        m.cancelled_and_stopped()
        m.repair_failed("unobservable")
        self.assertEqual(m.mode,"FAULT")
        self.assertIsNone(m.task)
if __name__=="__main__":unittest.main()
