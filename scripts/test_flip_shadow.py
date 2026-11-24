#!/usr/bin/env python3
"""Exercise the BR shadow state machine using unique, isolated ROS topics.
Requires a sourced ROS 2 Humble workspace containing nvwa_br_top_face.
Never publishes real mission, perception, or controller messages.
"""
import subprocess
import time
import uuid
from collections import deque

import rclpy
from nvwa_interfaces.msg import (
    FlipStageFeedback, FlipStageStatus, MissionDirective, TopFlipCandidate,
    TopFlipPlan, TowerState,
)

TOPICS = (
    "/br/mission/directives", "/br/mission/ack", "/br/mission/fault",
    "/br/tower/finished_reference", "/br/tower/observed",
    "/br/vision/top_flip_candidates", "/br/diagnostics/flip_stage",
    "/br/diagnostics/flip_stage_feedback",
)


def run():
    prefix = "/nvwa_test_" + uuid.uuid4().hex
    mapped = {t: prefix + t for t in TOPICS}
    cmd = ["ros2", "run", "nvwa_br_top_face", "br_flip_shadow", "--ros-args",
           "-p", "enable_shadow:=true", "-p", "stage_timeout_s:=5.0",
           "-r", "__node:=flip_shadow_" + prefix.split("_")[-1]]
    for src, dst in mapped.items():
        cmd += ["-r", src + ":=" + dst]
    rclpy.init()
    node = rclpy.create_node("flip_test_" + prefix.split("_")[-1])
    proc = None
    received = deque()
    def pub(typ, topic):
        return node.create_publisher(typ, mapped[topic], 10)
    refs = pub(TowerState, "/br/tower/finished_reference")
    directives = pub(MissionDirective, "/br/mission/directives")
    plans = pub(TopFlipPlan, "/br/vision/top_flip_candidates")
    feedback = pub(FlipStageFeedback, "/br/diagnostics/flip_stage_feedback")
    observations = pub(TowerState, "/br/tower/observed")
    subscription = node.create_subscription(
        FlipStageStatus, mapped["/br/diagnostics/flip_stage"], received.append, 10)
    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if proc.poll() is not None:
                raise RuntimeError("shadow node exited")
            rclpy.spin_once(node, timeout_sec=.02)
    def until(predicate, timeout, error):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return
            spin(.04)
        raise RuntimeError(error)
    def send(publisher, message):
        message.header.stamp = node.get_clock().now().to_msg()
        if isinstance(message, TowerState):
            message.first_evidence_header = message.header
        publisher.publish(message)
    def wait_phase(phase, seq=1):
        result = None
        def match():
            nonlocal result
            while received:
                s = received.popleft()
                if s.mission_sequence != seq:
                    continue
                if not s.diagnostic_only:
                    raise RuntimeError("non-diagnostic status")
                if s.phase != phase:
                    raise RuntimeError("expected %s, got %s: %s" % (phase, s.phase, s.reason))
                result = s
                return True
            return False
        until(match, 3, "missing phase " + phase)
        print("PASS", seq, phase, flush=True)
        return result
    def silence():
        spin(.15)
        if received:
            raise RuntimeError("unexpected phase transition")
    def identity(msg, seq):
        msg.mission_sequence = seq
        msg.reference_version = 1
        msg.tower_id = 3
        msg.operation_id = "shadow-test-" + str(seq)
        msg.target_up_color = "RED_UP"
    def state():
        s = TowerState()
        s.header.frame_id = "map"
        s.tower_id = s.site_id = 3
        s.layers_bottom_to_top = ["block350_red", "block350_blue", "top200"]
        s.top_orientation = "RED_UP"
        s.confidence = .99
        s.state_version = 1
        s.verified = True
        s.observed_pose.pose.orientation.w = 1.
        return s
    def start(seq, angle):
        d = MissionDirective()
        d.sequence = seq
        d.operation = "REPAIR_TOWER"
        d.source_event_id = "shadow-test-" + str(seq)
        d.tower_id = 3
        send(directives, d)
        spin(.1)
        p = TopFlipPlan()
        identity(p, seq)
        p.header.frame_id = "map"
        p.source_camera_frame = "test_camera"
        p.geometry_valid = True
        p.execution_authorized = False
        p.current_up_color = "MIXED" if angle else "RED_UP"
        p.current_object_pose_map.orientation.w = 1.
        c = TopFlipCandidate()
        c.angle_rad = angle
        if angle:
            c.axis_map.x = 1.
            c.target_object_pose_map.orientation.x = .7071067811865476
            c.target_object_pose_map.orientation.w = .7071067811865476
        else:
            c.target_object_pose_map.orientation.w = 1.
        p.candidates = [c]
        send(plans, p)
    def ack(status, healthy=True, stage_delta=0):
        f = FlipStageFeedback()
        identity(f, status.mission_sequence)
        f.phase = status.phase
        f.stage_sequence = status.stage_sequence + stage_delta
        f.healthy = healthy
        f.completed = f.confirmed = True
        send(feedback, f)
    try:
        proc = subprocess.Popen(cmd)
        until(lambda: all(p.get_subscription_count() > 0 for p in
                          (refs, directives, plans, feedback, observations)) and
              node.count_publishers(mapped["/br/diagnostics/flip_stage"]) > 0, 15, "DDS discovery timeout")
        send(refs, state())
        spin(.15)
        start(1, 1.5707963267948966)
        status = wait_phase("ALIGN")
        ack(status, stage_delta=1)
        silence()
        for next_phase in ("GRASP", "LIFT", "ROTATE", "PLACE", "RELEASE", "VERIFY"):
            old = status
            ack(status)
            status = wait_phase(next_phase)
            ack(old)
            silence()
        for _ in range(2):
            send(observations, state())
            silence()
        send(observations, state())
        wait_phase("DONE")
        start(2, 1.5707963267948966)
        status = wait_phase("ALIGN", 2)
        ack(status, healthy=False)
        wait_phase("FAULT", 2)
        start(3, 0.)
        wait_phase("VERIFY", 3)
        for _ in range(2):
            send(observations, state())
            silence()
        send(observations, state())
        wait_phase("DONE", 3)
        print("PASS: full sequence, wrong/duplicate feedback, fault, no-op path", flush=True)
    finally:
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run()
