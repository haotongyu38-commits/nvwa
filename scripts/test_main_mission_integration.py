#!/usr/bin/env python3
"""Isolated ROS graph integration: main BT -> transfer/Mustika -> terminal.
Synthetic diagnostic feedback ONLY. Never start Nav2, UART or production mission nodes.
"""
import os
import signal
import subprocess
import time
import uuid

os.environ["ROS_LOCALHOST_ONLY"] = "1"
import rclpy
from nvwa_interfaces.msg import (
    LocalizationHealth, MissionCandidate, MissionCandidateBatch, MainTaskStatus,
    MainTaskFeedback, MaterialPlan, MaterialStageFeedback, MaterialStageStatus,
    MaterialPlacementEvidence, MustikaTask, MustikaStageFeedback,
    MustikaStageStatus, MustikaPlacementEvidence, MissionDirective, TowerState,
)
from std_msgs.msg import String

TOPICS = (
    "/br/localization/health", "/br/diagnostics/mission_candidates",
    "/br/diagnostics/main_task_status", "/br/diagnostics/main_task_feedback",
    "/br/diagnostics/material_plan", "/br/diagnostics/material_stage",
    "/br/diagnostics/material_stage_feedback", "/br/diagnostics/material_placement_evidence",
    "/br/diagnostics/mustika_task", "/br/diagnostics/mustika_stage",
    "/br/diagnostics/mustika_stage_feedback", "/br/diagnostics/mustika_placement_evidence",
    "/br/mission/directives", "/br/mission/fault", "/br/tower/finished_reference",
)


def run():
    suffix = uuid.uuid4().hex
    prefix = "/nvwa_test_" + suffix
    mapped = {name: prefix + name for name in TOPICS}
    rclpy.init()
    node = rclpy.create_node("main_test_" + suffix)
    children = []
    subscriptions = []
    pubs = []
    main_events, material_events, ball_events, terminals = [], [], [], []
    health_enabled = True
    next_health = 0.

    def launch(pkg, exe, params):
        command = ["ros2", "run", pkg, exe, "--ros-args", "-r", "__node:=" + exe + "_" + suffix]
        for param in params:
            command += ["-p", param]
        for src, dst in mapped.items():
            command += ["-r", src + ":=" + dst]
        children.append(subprocess.Popen(command, start_new_session=True))

    def pub(msg, topic):
        p = node.create_publisher(msg, mapped[topic], 10)
        pubs.append(p)
        return p

    def sub(msg, topic, callback):
        s = node.create_subscription(msg, mapped[topic], callback, 10)
        subscriptions.append(mapped[topic])
        return s

    def send(p, m):
        m.header.frame_id = "map"
        m.header.stamp = node.get_clock().now().to_msg()
        p.publish(m)

    health_pub = pub(LocalizationHealth, "/br/localization/health")
    batches = pub(MissionCandidateBatch, "/br/diagnostics/mission_candidates")
    plans = pub(MaterialPlan, "/br/diagnostics/material_plan")
    mat_feedback = pub(MaterialStageFeedback, "/br/diagnostics/material_stage_feedback")
    mat_evidence = pub(MaterialPlacementEvidence, "/br/diagnostics/material_placement_evidence")
    ball_tasks = pub(MustikaTask, "/br/diagnostics/mustika_task")
    ball_feedback = pub(MustikaStageFeedback, "/br/diagnostics/mustika_stage_feedback")
    ball_evidence = pub(MustikaPlacementEvidence, "/br/diagnostics/mustika_placement_evidence")
    sub(MainTaskStatus, "/br/diagnostics/main_task_status", main_events.append)
    sub(MaterialStageStatus, "/br/diagnostics/material_stage", material_events.append)
    sub(MustikaStageStatus, "/br/diagnostics/mustika_stage", ball_events.append)
    sub(MainTaskFeedback, "/br/diagnostics/main_task_feedback", terminals.append)

    def pump(seconds):
        nonlocal next_health
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for child in children:
                if child.poll() is not None:
                    raise RuntimeError("Integration node exited: " + str(child.args))
            if health_enabled and time.monotonic() >= next_health:
                h = LocalizationHealth()
                h.odom_valid = h.global_pose_valid = True
                h.position_std_m = .01
                h.yaw_std_rad = .01
                send(health_pub, h)
                next_health = time.monotonic() + .08
            rclpy.spin_once(node, timeout_sec=.02)

    def wait(predicate, reason, timeout=4.):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            result = predicate()
            if result:
                return result
            pump(.04)
        raise RuntimeError(reason)

    def find(events, field, value, seq):
        for m in events:
            number = m.sequence if isinstance(m, MainTaskStatus) else m.mission_sequence
            if number == seq and getattr(m, field) == value:
                if not m.diagnostic_only or m.execution_authorized:
                    raise RuntimeError("Non-diagnostic output")
                return m
        return None

    def phase(events, field, value, seq):
        return wait(lambda: find(events, field, value, seq), "Missing " + value)

    def unchanged(events, seq, stage_seq):
        pump(.12)
        if any(m.mission_sequence == seq and m.stage_sequence > stage_seq for m in events):
            raise RuntimeError("Unexpected stage advancement")

    def candidate(task, identity, target):
        c = MissionCandidate()
        c.task, c.identity, c.target_id = task, identity, target
        c.expected_score = 10.
        c.success_probability = .9
        c.travel_s, c.operation_s = 1., 5.
        c.legal = c.evidence_fresh = c.reachable = c.hardware_ready = True
        return c

    def batch(revision, items):
        b = MissionCandidateBatch()
        b.world_revision = revision
        b.remaining_s, b.reserve_s = 60., 2.
        b.approved_inputs = b.safe_to_start = True
        b.candidates = items
        send(batches, b)

    def material_ack(s, holding, wrong=False, bound=True):
        f = MaterialStageFeedback()
        f.mission_sequence = s.mission_sequence
        f.operation_id, f.object, f.stage = s.operation_id, s.object, s.stage
        f.stage_sequence = s.stage_sequence + int(wrong)
        f.healthy = f.completed = f.confirmed = f.actuator_stopped = f.possession_known = True
        f.holding, f.target_bound = holding, bound
        f.evidence_header.frame_id = "map"
        f.evidence_header.stamp = node.get_clock().now().to_msg()
        send(mat_feedback, f)

    def material_observation(s, old=None):
        e = MaterialPlacementEvidence()
        e.mission_sequence, e.stage_sequence = s.mission_sequence, s.stage_sequence
        e.operation_id, e.object, e.target_id = s.operation_id, s.object, s.target_id
        e.independently_verified = e.destination_verified = True
        e.first_evidence_header.frame_id = "map"
        e.first_evidence_header.stamp = old if old is not None else node.get_clock().now().to_msg()
        send(mat_evidence, e)

    def ball_ack(s, holding):
        f = MustikaStageFeedback()
        f.mission_sequence, f.stage_sequence = s.mission_sequence, s.stage_sequence
        f.operation_id, f.stage = s.operation_id, s.stage
        f.healthy = f.completed = f.confirmed = f.actuator_stopped = f.possession_known = True
        f.holding = holding
        send(ball_feedback, f)

    def terminal(seq):
        m = wait(lambda: next((x for x in terminals if x.sequence == seq and x.completed), None),
                 "Missing terminal feedback")
        def ns(h):
            return h.stamp.sec * 1000000000 + h.stamp.nanosec
        assert m.healthy and m.hardware_confirmed and m.vision_confirmed
        assert m.actuator_stopped and m.empty_tool_confirmed
        assert 0 < ns(m.action_completion_header) < ns(m.first_evidence_header) <= ns(m.header)
        phase(main_events, "phase", "DONE", seq)

    try:
        launch("nvwa_br_repair_bt", "br_main_mission_shadow", ["enable_shadow:=true"])
        launch("nvwa_br_mission", "br_material_task_adapter", ["enable_shadow:=true"])
        launch("nvwa_br_mission", "br_mustika_shadow", ["enable_shadow:=true", "bind_main_task:=true"])
        wait(lambda: all(p.get_subscription_count() > 0 for p in pubs)
             and all(node.count_publishers(topic) > 0 for topic in subscriptions),
             "DDS discovery timeout", 20.)
        pump(.3)

        transfer = candidate("TRANSFER", "integration-transfer", 9)
        batch(1, [transfer])
        selected = phase(main_events, "phase", "SELECTED", 1)
        phase(main_events, "phase", "AWAIT_TASK_ADAPTER", 1)
        p = MaterialPlan()
        p.mission_sequence, p.world_revision = selected.sequence, selected.world_revision
        p.identity = p.operation_id = selected.identity
        p.task, p.target_id = selected.task, selected.target_id
        p.objects, p.approved_plan = ["block350_red"], True
        pump(.08)
        send(plans, p)
        s = phase(material_events, "stage", "ACQUIRE", 1)
        material_ack(s, False, wrong=True)
        unchanged(material_events, 1, s.stage_sequence)
        material_ack(s, False, bound=False)
        unchanged(material_events, 1, s.stage_sequence)
        material_ack(s, False)
        for stage, held in (("ALIGN", False), ("GRASP", True), ("CARRY", True),
                            ("PLACE", True), ("RELEASE", False)):
            s = phase(material_events, "stage", stage, 1)
            pump(.06)
            material_ack(s, held)
        s = phase(material_events, "stage", "VERIFY", 1)
        material_observation(s, selected.header.stamp)
        pump(.12)
        for _ in range(2):
            material_observation(s)
            pump(.12)
            assert not find(main_events, "phase", "DONE", 1)
            assert not any(x.sequence == 1 and x.completed for x in terminals)
        material_observation(s)
        terminal(1)
        print("PASS: transfer task, wrong stage/target rejection, post-release evidence", flush=True)

        # The completed identity must not be allocated again.
        pump(.12)
        batch(2, [transfer])
        pump(.25)
        assert not find(main_events, "phase", "SELECTED", 2)
        ball = candidate("COLLECT_MUSTIKA", "integration-ball", 10)
        batch(3, [ball])
        selected = phase(main_events, "phase", "SELECTED", 2)
        phase(main_events, "phase", "AWAIT_TASK_ADAPTER", 2)
        b = MustikaTask()
        b.mission_sequence, b.world_revision = selected.sequence, selected.world_revision
        b.operation_id, b.target_id = selected.identity, selected.target_id
        b.destination_id = "synthetic-test-region"
        b.destination_max.x = b.destination_max.y = b.destination_max.z = 1.
        b.radius_m = .105
        b.measured_destination = True
        pump(.08)
        send(ball_tasks, b)
        for stage, held in (("APPROACH", False), ("ALIGN", False), ("GRASP", True),
                            ("LIFT", True), ("TRANSPORT", True), ("PLACE", True), ("RELEASE", False)):
            s = phase(ball_events, "stage", stage, 2)
            pump(.06)
            ball_ack(s, held)
        s = phase(ball_events, "stage", "VERIFY", 2)
        for i in range(3):
            e = MustikaPlacementEvidence()
            e.mission_sequence, e.operation_id, e.destination_id = 2, s.operation_id, s.destination_id
            e.radius_m, e.confidence, e.independently_verified = .105, .99, True
            e.center_map.x = e.center_map.y = e.center_map.z = .5
            e.first_evidence_header.frame_id = "map"
            e.first_evidence_header.stamp = node.get_clock().now().to_msg()
            send(ball_evidence, e)
            pump(.12)
            if i < 2:
                assert not find(main_events, "phase", "DONE", 2)
        terminal(2)
        print("PASS: Mustika task and shared terminal feedback", flush=True)

        pump(.12)
        batch(4, [candidate("TRANSFER", "integration-fault", 11)])
        phase(main_events, "phase", "SELECTED", 3)
        phase(main_events, "phase", "AWAIT_TASK_ADAPTER", 3)
        health_enabled = False
        phase(main_events, "phase", "FAULT_OR_INTERRUPTED", 3)
        health_enabled = True
        pump(.2)
        batch(5, [candidate("TRANSFER", "must-not-resume", 12)])
        pump(.3)
        assert not find(main_events, "phase", "SELECTED", 4)
        print("PASS: localization loss latches main task; no automatic restart", flush=True)
    finally:
        for child in children:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGTERM)
        for child in children:
            try:
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run()
