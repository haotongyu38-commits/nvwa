#!/usr/bin/env python3
"""Isolated recovery advisor regression; all inputs are synthetic.
No actuator, HOLD release, production command, or physical vision is started.
"""
import os
import signal
import subprocess
import time
import uuid

os.environ["ROS_LOCALHOST_ONLY"] = "1"
import rclpy
from builtin_interfaces.msg import Time
from std_msgs.msg import String
from nvwa_interfaces.msg import (
    MaterialRecoveryStop, MaterialRecoveryAdvice, TowerLayerEvidenceArray,
    TowerLayerMeasurement, MissionPlanningSnapshot, MissionInventoryItem,
    EightTowerWorld, LocalizationHealth,
)

TOPICS = {
    "checkpoint": (String, "/br/diagnostics/material_checkpoint"),
    "stop": (MaterialRecoveryStop, "/br/diagnostics/material_recovery_stop"),
    "prefix": (TowerLayerEvidenceArray, "/br/diagnostics/recovery_prefix"),
    "inventory": (MissionPlanningSnapshot, "/br/diagnostics/planning_snapshot"),
    "world": (EightTowerWorld, "/br/world/eight_towers"),
    "health": (LocalizationHealth, "/br/localization/health"),
    "advice": (MaterialRecoveryAdvice, "/br/diagnostics/material_recovery_advice"),
}

def run():
    suffix = uuid.uuid4().hex
    names = {k: "/nvwa_recovery_test_" + suffix + v[1] for k, v in TOPICS.items()}
    rclpy.init()
    node = rclpy.create_node("recovery_test_" + suffix)
    pubs = {k: node.create_publisher(v[0], names[k], 10)
            for k, v in TOPICS.items() if k != "advice"}
    results = []
    sub = node.create_subscription(MaterialRecoveryAdvice, names["advice"], results.append, 10)
    command = ["ros2", "run", "nvwa_br_mission", "br_material_recovery_advisor",
               "--ros-args", "-r", "__node:=recovery_advisor_" + suffix, "-p", "enable_shadow:=true"]
    for k, (_, src) in TOPICS.items():
        command += ["-r", src + ":=" + names[k]]
    child = None

    def now_ns():
        return node.get_clock().now().nanoseconds

    def tm(t):
        return Time(sec=t // 1000000000, nanosec=t % 1000000000)

    def send(key, msg, t=None):
        msg.header.frame_id = "map"
        msg.header.stamp = tm(now_ns() if t is None else t)
        pubs[key].publish(msg)

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if child.poll() is not None:
                raise RuntimeError("Recovery advisor exited")
            rclpy.spin_once(node, timeout_sec=.01)

    def wait(predicate, reason, timeout=3.):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            value = predicate()
            if value:
                return value
            pump(.015)
        raise RuntimeError(reason + "; recent advice=" + str([(m.interrupted_sequence, m.reason) for m in results[-5:]]))

    def expect(seq, reason, valid, since=0):
        def matches():
            return next((m for m in results[since:] if m.interrupted_sequence == seq and
                         m.reason == reason and m.valid == valid), None)
        m = wait(matches, "Missing " + reason)
        assert m.diagnostic_only and not m.execution_authorized
        if not valid:
            assert not m.remaining_objects and not m.remaining_source_ids
        return m

    def health():
        h = LocalizationHealth()
        h.odom_valid = h.global_pose_valid = True
        h.position_std_m = h.yaw_std_rad = .01
        send("health", h)

    def checkpoint(seq, full=False):
        t = now_ns()
        stamps = [t / 1e9 - .2]
        if full:
            stamps.append(t / 1e9 - .1)
        text = "NVWA_MATERIAL_CHECKPOINT_V1\n"
        text += f"{seq} 7 2 1 8 {t / 1e9:.9f}\n"
        text += f'"goal:build{seq}" "BUILD_TOWER" "goal:build{seq}" "rule" "RED_UP" "FAULT_STOP_UNCONFIRMED" "ACQUIRE"\n'
        text += '2 "block350_red" "top200"\n2 "red" "top"\n'
        text += str(len(stamps)) + " " + " ".join(str(x) for x in stamps) + "\n"
        m = String(data=text)
        pubs["checkpoint"].publish(m)
        expect(seq, "WAIT_FRESH_STOP_EMPTY_TOOL_AND_LOCALIZATION", False)
        return m

    def stop(seq, holding=False, wrong=False):
        m = MaterialRecoveryStop()
        m.interrupted_sequence = seq
        m.operation_id = "wrong" if wrong else "goal:build" + str(seq)
        m.target_id = 2
        m.controller_healthy = m.actuator_stopped = m.possession_known = True
        m.holding = holding
        send("stop", m)
        return m.header.stamp

    def prefix(types, first, verified=True, color="UNKNOWN"):
        m = TowerLayerEvidenceArray()
        m.tower_id = m.site_id = 2
        m.source_camera_frame = "synthetic_optical"
        m.evidence_origin = "recovery_prefix_diagnostic"
        m.known_site = m.camera_to_map_tf_verified = True
        m.task_exterior_verified = m.task_clearance_verified = verified
        m.first_evidence_header.frame_id = "map"
        m.first_evidence_header.stamp = first
        m.semantic_up_color = color
        for name in types:
            l = TowerLayerMeasurement()
            l.class_name = name
            l.task_exterior_observed = verified
            m.measured_layers_bottom_to_top.append(l)
        send("prefix", m)

    def world_and_inventory(available=True, revision=8, inventory_revision=None, occupied=False):
        w = EightTowerWorld()
        w.world_revision = revision
        w.reference_exists[1] = occupied
        send("world", w)
        s = MissionPlanningSnapshot()
        s.world_revision = revision if inventory_revision is None else inventory_revision
        s.approved_inputs = True
        i = MissionInventoryItem()
        i.header.frame_id = "map"
        i.header.stamp = tm(now_ns())
        i.item_id, i.object = "top", "top200"
        i.available, i.verified = available, True
        s.inventory = [i]
        send("inventory", s)
        health()

    def scene(seq, types, *, available=True, before_stop=False, verified=True,
              color="UNKNOWN", wrong_stop=False, holding=False, inventory_revision=None, occupied=False):
        stop_stamp = stop(seq, holding=holding, wrong=wrong_stop)
        pump(.025)
        first = stop_stamp if before_stop else tm(now_ns())
        pump(.015)
        prefix(types, first, verified, color)
        world_and_inventory(available, inventory_revision=inventory_revision, occupied=occupied)

    try:
        child = subprocess.Popen(command, start_new_session=True)
        wait(lambda: all(p.get_subscription_count() > 0 for p in pubs.values()) and
             node.count_publishers(names["advice"]) > 0, "DDS discovery", 20.)
        pump(.1)
        checkpoint(1)
        scene(1, ["block350_red"], wrong_stop=True)
        expect(1, "WAIT_FRESH_STOP_EMPTY_TOOL_AND_LOCALIZATION", False, len(results))
        assert not any(m.valid for m in results)
        scene(1, ["block350_red"], before_stop=True)
        expect(1, "WAIT_FRESH_WORLD_AND_POST_STOP_PREFIX", False, len(results))
        assert not any(m.valid for m in results)
        scene(1, ["block350_blue"])
        expect(1, "PREFIX_MISMATCH_MANUAL_RECONCILIATION", False)
        scene(1, ["block350_red"], available=False)
        expect(1, "REMAINING_INVENTORY_UNCONFIRMED", False)
        scene(1, ["block350_red"], inventory_revision=7)
        expect(1, "REMAINING_INVENTORY_UNCONFIRMED", False, len(results))
        scene(1, ["block350_red"], occupied=True)
        expect(1, "WAIT_FRESH_WORLD_AND_POST_STOP_PREFIX", False, len(results))
        scene(1, ["block350_red"])
        m = expect(1, "REPLAN_REMAINING_SUFFIX_ONLY", True)
        assert list(m.verified_prefix) == ["block350_red"]
        assert list(m.observed_prefix) == ["block350_red"]
        assert list(m.remaining_objects) == ["top200"] and list(m.remaining_source_ids) == ["top"]
        since = len(results)
        stop(1, holding=True)
        expect(1, "WAIT_FRESH_STOP_EMPTY_TOOL_AND_LOCALIZATION", False, since)
        scene(1, ["block350_red"])
        expect(1, "REPLAN_REMAINING_SUFFIX_ONLY", True, len(results))
        since = len(results)
        pump(.65)
        expect(1, "WAIT_FRESH_STOP_EMPTY_TOOL_AND_LOCALIZATION", False, since)
        print("PASS: identity, pre-stop evidence, prefix, inventory, world, stop and TTL gates", flush=True)

        checkpoint(2, full=True)
        scene(2, ["block350_red", "top200"], color="BLUE_UP")
        expect(2, "TOP_COLOR_MISMATCH", False)
        scene(2, ["block350_red", "top200"], color="RED_UP")
        m = expect(2, "VERIFY_AND_COMMIT_REFERENCE_ONLY", True)
        assert not m.remaining_objects and not m.remaining_source_ids
        print("PASS: fully placed tower color gate; reference advice only", flush=True)
    finally:
        if child is not None:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGTERM)
            try:
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    run()
