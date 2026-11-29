#!/usr/bin/env python3
"""Isolated ROS graph integration: main BT -> transfer/Mustika -> terminal.
Synthetic diagnostic feedback ONLY. Never start Nav2, UART or production mission nodes.
"""
import argparse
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
    EightTowerWorld, TopFlipPlan, TopFlipCandidate, FlipStageStatus, FlipStageFeedback,
    MissionPlanningSnapshot, MissionGoal, MissionInventoryItem,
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
    "/br/world/eight_towers", "/br/tower/observed", "/br/vision/top_flip_candidates",
    "/br/diagnostics/flip_stage", "/br/diagnostics/flip_stage_feedback",
    "/br/diagnostics/mission_scheduling", "/br/diagnostics/material_checkpoint",
    "/br/mission/ack", "/br/diagnostics/material_target_alignment",
    "/br/diagnostics/planning_snapshot",
)


def run(automatic=False, generated=False):
    automatic = automatic or generated
    suffix = uuid.uuid4().hex
    prefix = "/nvwa_test_" + suffix
    mapped = {name: prefix + name for name in TOPICS}
    rclpy.init()
    node = rclpy.create_node("main_test_" + suffix)
    children = []
    subscriptions = []
    pubs = []
    main_events, material_events, ball_events, terminals, flip_events = [], [], [], [], []
    scheduling_events, generated_batches = [], []
    current_world = None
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
    batches = None if generated else pub(MissionCandidateBatch, "/br/diagnostics/mission_candidates")
    if generated:
        snapshots = pub(MissionPlanningSnapshot, "/br/diagnostics/planning_snapshot")
        sub(MissionCandidateBatch, "/br/diagnostics/mission_candidates", generated_batches.append)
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
    if automatic:
        world_pub = pub(EightTowerWorld, "/br/world/eight_towers")
        observed_pub = pub(TowerState, "/br/tower/observed")
        refs_pub = pub(TowerState, "/br/tower/finished_reference")
        flip_plans = pub(TopFlipPlan, "/br/vision/top_flip_candidates")
        flip_feedback = pub(FlipStageFeedback, "/br/diagnostics/flip_stage_feedback")
        interrupts = pub(MissionDirective, "/br/mission/directives")
        sub(FlipStageStatus, "/br/diagnostics/flip_stage", flip_events.append)
        sub(String, "/br/diagnostics/mission_scheduling", lambda m: scheduling_events.append(m.data))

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
                if not m.diagnostic_only or getattr(m, 'execution_authorized', False):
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
        if automatic:
            c.goal_id = identity
            c.identity = "goal:" + identity
            c.objects = ["mustika" if task == "COLLECT_MUSTIKA" else "block350_red"]
            c.source_item_ids = ["item-" + identity]
            if task == "COLLECT_MUSTIKA":
                c.destination_id = "synthetic-test-region"
                c.destination_max.x = c.destination_max.y = c.destination_max.z = 1.
                c.radius_m = .105
                c.measured_destination = True
            if task == "BUILD_TOWER":
                c.rule_id, c.target_up_color = "synthetic-rule", "RED_UP"
                c.objects = ["block350_red", "top200"]
                c.source_item_ids = ["base-" + identity, "top-" + identity]
        return c

    def planning_snapshot(revision, items, *, stamp=None, approved=True, include_inventory=True):
        b = MissionPlanningSnapshot()
        b.header.frame_id = "map"
        b.header.stamp = stamp if stamp is not None else node.get_clock().now().to_msg()
        b.world_revision = revision
        b.remaining_s, b.reserve_s = 60., 2.
        b.approved_inputs = approved
        b.safe_to_start = True
        stock = {}
        for c in items:
            g = MissionGoal()
            g.header = b.header
            g.goal_id, g.task, g.target_id = c.goal_id, c.task, c.target_id
            g.rule_id, g.target_up_color, g.repair_action = c.rule_id, c.target_up_color, c.repair_action
            g.objects = c.objects
            g.expected_score, g.success_probability = c.expected_score, c.success_probability
            g.travel_s, g.operation_s = c.travel_s, c.operation_s
            g.approved = g.destination_verified = g.reachable = g.hardware_ready = True
            g.destination_empty = c.task != "REPAIR_TOWER"
            g.destination_id = c.destination_id
            g.destination_min, g.destination_max = c.destination_min, c.destination_max
            g.radius_m, g.measured_destination = c.radius_m, c.measured_destination
            b.goals.append(g)
            for item_id, kind in zip(c.source_item_ids, c.objects):
                item = MissionInventoryItem()
                item.header = b.header
                item.item_id, item.object = item_id, kind
                item.available = item.verified = True
                stock[item_id] = item
        if include_inventory:
            b.inventory = list(stock.values())
        return b

    def update_world(revision, items):
        nonlocal current_world
        if not automatic:
            return
        if current_world is None or current_world.world_revision != revision:
            # Every ordinary synthetic scene is empty unless explicitly populated.
            # Repair fixtures are established separately by repair_world().
            assert not any(c.task == "REPAIR_TOWER" for c in items)
            current_world = EightTowerWorld()
            current_world.world_revision = revision
        send(world_pub, current_world)
        pump(.06)

    def batch(revision, items):
        update_world(revision, items)
        if generated:
            b = planning_snapshot(revision, items)
            start = len(generated_batches)
            snapshots.publish(b)
            actual = wait(lambda: next((x for x in generated_batches[start:]
                                        if x.header.stamp == b.header.stamp), None),
                          "No candidate batch preserving acquisition timestamp")
            assert actual.approved_inputs and actual.safe_to_start
            assert actual.world_revision == revision and actual.remaining_s == b.remaining_s
            assert sorted(x.identity for x in actual.candidates) == sorted(x.identity for x in items)
            for c in actual.candidates:
                expected = next(x for x in items if x.identity == c.identity)
                assert list(c.source_item_ids) == list(expected.source_item_ids)
            return
        b = MissionCandidateBatch()
        b.world_revision = revision
        b.remaining_s, b.reserve_s = 60., 2.
        b.approved_inputs = b.safe_to_start = True
        b.candidates = items
        send(batches, b)

    def material_ack(s, holding, wrong=False, bound=True, wrong_source=False):
        f = MaterialStageFeedback()
        f.mission_sequence = s.mission_sequence
        f.operation_id, f.object, f.stage = s.operation_id, s.object, s.stage
        f.stage_sequence = s.stage_sequence + int(wrong)
        f.healthy = f.completed = f.confirmed = f.actuator_stopped = f.possession_known = True
        f.holding, f.target_bound = holding, bound
        f.source_item_id = 'wrong-source' if wrong_source else s.source_item_id
        f.evidence_header.frame_id = "map"
        f.evidence_header.stamp = node.get_clock().now().to_msg()
        send(mat_feedback, f)

    def material_observation(s, old=None):
        e = MaterialPlacementEvidence()
        e.mission_sequence, e.stage_sequence = s.mission_sequence, s.stage_sequence
        e.operation_id, e.object, e.target_id = s.operation_id, s.object, s.target_id
        e.independently_verified = e.destination_verified = True
        e.source_item_id = s.source_item_id
        e.first_evidence_header.frame_id = "map"
        e.first_evidence_header.stamp = old if old is not None else node.get_clock().now().to_msg()
        send(mat_evidence, e)

    def ball_ack(s, holding):
        f = MustikaStageFeedback()
        f.mission_sequence, f.stage_sequence = s.mission_sequence, s.stage_sequence
        f.operation_id, f.stage = s.operation_id, s.stage
        f.healthy = f.completed = f.confirmed = f.actuator_stopped = f.possession_known = True
        f.holding = holding
        f.source_item_id = s.source_item_id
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

    def repair_world(revision, ref_stamp):
        nonlocal current_world
        # Synthetic fixture only: a known mixed top at site 3, reference red.
        def state(color, version):
            s = TowerState()
            s.header.frame_id = "map"
            s.header.stamp = node.get_clock().now().to_msg()
            s.first_evidence_header = s.header
            s.tower_id = s.site_id = 3
            s.state_version = version
            s.layers_bottom_to_top = ["block350_red", "top200"]
            s.top_orientation = color
            s.confidence = .99
            s.verified = True
            return s
        r = state("RED_UP", 7)
        r.header.stamp = ref_stamp
        r.first_evidence_header = r.header
        o = state("MIXED", 0)
        w = EightTowerWorld()
        w.world_revision = revision
        w.finished_reference[2] = r
        w.observed[2] = o
        w.reference_exists[2] = w.observed_fresh[2] = w.unresolved_change[2] = True
        w.change_event_version[2] = 4
        current_world = w
        send(world_pub, w)
        return r

    def repair_candidate():
        c = candidate("REPAIR_TOWER", "integration-repair", 3)
        c.identity = "repair:3:7:4:FLIP_90_CANDIDATE"
        c.reference_version, c.change_event_version = 7, 4
        c.repair_action, c.target_up_color = "FLIP_90_CANDIDATE", "RED_UP"
        c.objects, c.source_item_ids = [], []
        return c

    def flip_ack(s, held, stopped=True):
        f = FlipStageFeedback()
        f.mission_sequence, f.stage_sequence = s.mission_sequence, s.stage_sequence
        f.operation_id, f.target_up_color = s.operation_id, s.target_up_color
        f.reference_version, f.tower_id, f.phase = s.reference_version, s.tower_id, s.phase
        f.healthy = f.completed = f.confirmed = f.possession_known = True
        f.actuator_stopped, f.holding = stopped, held
        send(flip_feedback, f)

    try:
        launch("nvwa_br_repair_bt", "br_main_mission_shadow", ["enable_shadow:=true", "automatic_material_plan:=" + str(automatic).lower()])
        launch("nvwa_br_mission", "br_material_task_adapter", ["enable_shadow:=true", "automatic_material_plan:=" + str(automatic).lower()])
        launch("nvwa_br_mission", "br_mustika_shadow", ["enable_shadow:=true", "bind_main_task:=true", "automatic_material_plan:=" + str(automatic).lower()])
        if automatic:
            launch("nvwa_br_top_face", "br_flip_shadow", ["enable_shadow:=true", "bind_main_task:=true"])
        if generated:
            launch("nvwa_br_world_state", "br_mission_generator", ["enable_shadow:=true"])
        wait(lambda: all(p.get_subscription_count() > 0 for p in pubs)
             and all(node.count_publishers(topic) > 0 for topic in subscriptions),
             "DDS discovery timeout", 20.)
        pump(.3)

        transfer = candidate("TRANSFER", "integration-transfer", 9)
        if generated:
            update_world(1, [transfer])
            bad = planning_snapshot(1, [transfer], include_inventory=False)
            start = len(generated_batches)
            snapshots.publish(bad)
            wait(lambda: next((x for x in generated_batches[start:] if x.header.stamp == bad.header.stamp), None),
                 "Missing insufficient-inventory result")
            assert not generated_batches[-1].candidates
            pump(.08)
            assert not find(main_events, "phase", "SELECTED", 1)
            bad = planning_snapshot(1, [transfer], approved=False)
            start = len(generated_batches)
            snapshots.publish(bad)
            result = wait(lambda: next((x for x in generated_batches[start:] if x.header.stamp == bad.header.stamp), None),
                          "Missing rejected-input result")
            assert not result.approved_inputs and not result.candidates
            assert not find(main_events, "phase", "SELECTED", 1)
        batch(1, [transfer])
        selected = phase(main_events, "phase", "SELECTED", 1)
        phase(main_events, "phase", "AWAIT_TASK_ADAPTER", 1)
        p = MaterialPlan()
        p.mission_sequence, p.world_revision = selected.sequence, selected.world_revision
        p.identity = p.operation_id = selected.identity
        p.task, p.target_id = selected.task, selected.target_id
        p.objects, p.approved_plan = ["block350_red"], True
        pump(.08)
        if not automatic:
            send(plans, p)
        s = phase(material_events, "stage", "ACQUIRE", 1)
        if automatic:
            assert s.source_item_id == transfer.source_item_ids[0]
            material_ack(s, False, wrong_source=True)
            unchanged(material_events, 1, s.stage_sequence)
        material_ack(s, False, wrong=True)
        unchanged(material_events, 1, s.stage_sequence)
        material_ack(s, False, bound=False)
        unchanged(material_events, 1, s.stage_sequence)
        material_ack(s, False)
        for stage, held in (("ALIGN", False), ("GRASP", True), ("CARRY", True),
                            ("PLACE", True), ("RELEASE", False)):
            s = phase(material_events, "stage", stage, 1)
            pump(.06)
            if automatic and stage == "CARRY":
                ref_stamp = node.get_clock().now().to_msg()
                pump(.06)
                repair_world(2, ref_stamp)
                pump(.08)
                batch(2, [repair_candidate()])
                pump(.15)
                assert not find(main_events, "phase", "SELECTED", 2)
                assert not flip_events
                wait(lambda: any(x.startswith("REPAIR_DEFERRED_UNTIL_VERIFIED_TASK_BOUNDARY:") for x in scheduling_events),
                     "Missing deferred repair diagnostic")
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
        if automatic:
            wait(lambda: any(x.startswith("VERIFIED_BOUNDARY_REQUIRE_FRESH_PLAN:") for x in scheduling_events),
                 "Missing verified boundary diagnostic")
            # A candidate acquired during CARRY but delivered after DONE must
            # not be selected, even if it still falls within the freshness TTL.
            # Use the terminal feedback stamp (no later than the boundary receipt).
            old = MissionCandidateBatch()
            old.header.frame_id = "map"
            old.header.stamp = next(x.header.stamp for x in terminals if x.sequence == 1 and x.completed)
            old.world_revision = 2
            old.remaining_s, old.reserve_s = 60., 2.
            old.approved_inputs = old.safe_to_start = True
            old.candidates = [candidate("TRANSFER", "pre-boundary-replay", 9)]
            if generated:
                # Replay the original acquisition through the real generator, not directly to the BT.
                update_world(2, [])
                replay = planning_snapshot(2, list(old.candidates), stamp=old.header.stamp)
                start = len(generated_batches)
                snapshots.publish(replay)
                result = wait(lambda: next((x for x in generated_batches[start:] if x.header.stamp == replay.header.stamp), None),
                              "Generator restamped delayed planning snapshot")
                assert result.approved_inputs and len(result.candidates) == 1
            else:
                batches.publish(old)
            pump(.1)
            assert not find(main_events, "phase", "SELECTED", 2)
        print("PASS: transfer task, wrong stage/target rejection, post-release evidence", flush=True)

        # The completed identity must not be allocated again.
        pump(.12)
        batch(2, [transfer])
        if automatic:
            pump(.12)
            reused = candidate('TRANSFER', 'different-goal', 9)
            reused.source_item_ids = transfer.source_item_ids
            batch(2, [reused])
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
        if not automatic:
            send(ball_tasks, b)
        for stage, held in (("APPROACH", False), ("ALIGN", False), ("GRASP", True),
                            ("LIFT", True), ("TRANSPORT", True), ("PLACE", True), ("RELEASE", False)):
            s = phase(ball_events, "stage", stage, 2)
            pump(.06)
            if automatic:
                assert s.source_item_id == ball.source_item_ids[0]
            ball_ack(s, held)
        s = phase(ball_events, "stage", "VERIFY", 2)
        for i in range(3):
            e = MustikaPlacementEvidence()
            e.mission_sequence, e.operation_id, e.destination_id = 2, s.operation_id, s.destination_id
            e.radius_m, e.confidence, e.independently_verified = .105, .99, True
            e.source_item_id = s.source_item_id
            e.center_map.x = e.center_map.y = e.center_map.z = .5
            e.first_evidence_header.frame_id = "map"
            e.first_evidence_header.stamp = node.get_clock().now().to_msg()
            send(ball_evidence, e)
            pump(.12)
            if i < 2:
                assert not find(main_events, "phase", "DONE", 2)
        terminal(2)
        print("PASS: Mustika task and shared terminal feedback", flush=True)

        if automatic:
            # A new world and fresh batch are required after the carrying task.
            pump(.12)
            ref_stamp = node.get_clock().now().to_msg()
            pump(.06)
            ref = repair_world(4, ref_stamp)
            pump(.08)
            batch(4, [repair_candidate()])
            selected = phase(main_events, "phase", "SELECTED", 3)
            assert selected.task == "REPAIR_TOWER" and selected.reference_version == 7
            repair_world(4, ref_stamp)
            pump(.08)
            plan = TopFlipPlan()
            plan.mission_sequence, plan.reference_version = selected.sequence, selected.reference_version
            plan.operation_id, plan.tower_id, plan.target_up_color = selected.identity, 3, "RED_UP"
            plan.current_up_color, plan.geometry_valid = "MIXED", True
            plan.current_object_pose_map.orientation.w = 1.
            item = TopFlipCandidate()
            item.angle_rad = 1.5707963267948966
            item.axis_map.x = 1.
            item.target_object_pose_map.orientation.x = item.target_object_pose_map.orientation.w = .7071067811865476
            item.static_grasp_screen_passed = True
            plan.candidates = [item]
            send(flip_plans, plan)
            s = phase(flip_events, "phase", "ALIGN", 3)
            flip_ack(s, False, stopped=False)
            unchanged(flip_events, 3, s.stage_sequence)
            for stage, held in (("ALIGN", False), ("GRASP", True), ("LIFT", True),
                                ("ROTATE", True), ("PLACE", True), ("RELEASE", False)):
                s = phase(flip_events, "phase", stage, 3)
                pump(.06)
                flip_ack(s, held)
            phase(flip_events, "phase", "VERIFY", 3)
            for i in range(3):
                ref.first_evidence_header.frame_id = "map"
                ref.first_evidence_header.stamp = node.get_clock().now().to_msg()
                send(observed_pub, ref)
                pump(.12)
                if i < 2:
                    assert not find(main_events, "phase", "DONE", 3)
            terminal(3)
            print("PASS: repair selection, stopped feedback, post-release evidence", flush=True)

            pump(.12)
            build = candidate("BUILD_TOWER", "integration-build", 5)
            batch(5, [build])
            selected = phase(main_events, "phase", "SELECTED", 4)
            for index in range(2):
                for stage, held in (("ACQUIRE", False), ("ALIGN", False), ("GRASP", True),
                                    ("CARRY", True), ("PLACE", True), ("RELEASE", False)):
                    s = wait(lambda: next((x for x in material_events if x.mission_sequence == 4
                                           and x.object_index == index and x.stage == stage), None),
                             "Missing build stage " + stage)
                    assert s.source_item_id == build.source_item_ids[index] and s.diagnostic_only
                    pump(.06)
                    material_ack(s, held)
                s = wait(lambda: next((x for x in material_events if x.mission_sequence == 4
                                       and x.object_index == index and x.stage == "VERIFY"), None),
                         "Missing build VERIFY")
                for _ in range(3):
                    material_observation(s)
                    pump(.12)
            phase(material_events, "stage", "WAIT_COMMITTED_REFERENCE", 4)
            assert not find(main_events, "phase", "DONE", 4)
            reference = TowerState()
            reference.tower_id = reference.site_id = 5
            reference.state_version = 1
            reference.layers_bottom_to_top = build.objects
            reference.top_orientation = build.target_up_color
            reference.confidence = .99
            reference.verified = True
            reference.build_mission_sequence = selected.sequence
            reference.build_operation_id = selected.identity
            reference.first_evidence_header.frame_id = "map"
            reference.first_evidence_header.stamp = node.get_clock().now().to_msg()
            send(refs_pub, reference)
            terminal(4)
            print("PASS: multi-layer build and committed reference gate", flush=True)

            pump(.12)
            batch(6, [candidate("TRANSFER", "integration-interrupt", 11)])
            phase(main_events, "phase", "SELECTED", 5)
            for stage, held in (("ACQUIRE", False), ("ALIGN", False), ("GRASP", True)):
                s = phase(material_events, "stage", stage, 5)
                pump(.06)
                material_ack(s, held)
            phase(material_events, "stage", "CARRY", 5)
            d = MissionDirective()
            d.operation, d.sequence = "CANCEL_CURRENT_NAV", 100
            send(interrupts, d)
            phase(main_events, "phase", "INTERRUPTED_STOP_UNCONFIRMED", 5)
            phase(material_events, "stage", "FAULT_STOP_UNCONFIRMED", 5)
            batch(7, [candidate("TRANSFER", "must-not-restart", 12)])
            pump(.3)
            assert not find(main_events, "phase", "SELECTED", 6)
            assert not any(x.sequence == 5 and x.completed for x in terminals)
            print("PASS: carrying-task interruption is latched, no invented resume", flush=True)
            return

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
    parser = argparse.ArgumentParser()
    parser.add_argument("--automatic", action="store_true")
    parser.add_argument("--generated", action="store_true", help="Run automatic mode through real candidate generator")
    args = parser.parse_args()
    run(args.automatic, args.generated)
