import asyncio
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from aiohttp import CookieJar
from aiohttp.test_utils import TestClient, TestServer

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from server import Gateway, Ros, create_app, summary, clean
from install_preview import plan, apply, restore, ANCHORS, BASE

class FakeRos:
    available = True
    error = ""
    started = time.monotonic() - 10
    def __init__(self):
        self.closed = False
        self.watching = False
    def graph(self):
        return {"nodes": ["/camera"], "topics": [{"name": "/demo", "types": ["std_msgs/msg/String"],
                "publishers": 1, "watching": self.watching, "hz": None, "age": None}], "camera_active": False}
    def sample(self, name):
        return {"message": {"data": "<script>alert(1)</script>"}, "age": .1}
    def watch(self, name, enabled=True):
        if name != "/demo":
            raise ValueError("unknown topic")
        self.watching = enabled
    async def parameters(self, node):
        if node != "/camera":
            raise ValueError("unknown node")
        return [{"name": "gain", "type": 2, "value": 10, "read_only": False}]
    async def set_parameter(self, node, name, value):
        if node != "/camera" or name != "gain" or type(value) is not int:
            raise ValueError("not allowed")
        return {"name": name, "value": value}
    def close(self):
        self.closed = True

class GatewayTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.ros = FakeRos()
        self.g = Gateway(self.root, self.root / "frames", "test-only-token", ros=self.ros, profile="b54-all")
        self.client = TestClient(TestServer(create_app(self.g)), cookie_jar=CookieJar(unsafe=True))
        await self.client.start_server()
    async def asyncTearDown(self):
        await self.client.close()
        self.temp.cleanup()
    async def login(self):
        result = await self.client.post("/api/login", json={"token": "test-only-token"})
        self.assertEqual(result.status, 200)
    async def test_authentication_and_expiry(self):
        self.assertEqual((await self.client.get("/")).status, 200)
        self.assertEqual((await self.client.get("/api/state")).status, 401)
        self.assertEqual((await self.client.post("/api/login", json={"token": "bad"})).status, 401)
        await self.login()
        r = await self.client.get("/api/state")
        self.assertEqual(r.status, 200)
        self.assertEqual((await r.json())["ros"]["nodes"], ["/camera"])
        self.g.sessions = {k: 0 for k in self.g.sessions}
        self.assertEqual((await self.client.get("/api/state")).status, 401)
    async def test_cross_origin_and_non_json_rejected(self):
        await self.login()
        r = await self.client.post("/api/module", json={"action": "start"}, headers={"Origin": "https://other.invalid"})
        self.assertEqual(r.status, 403)
        r = await self.client.post("/api/module", data={"action": "start"})
        self.assertEqual(r.status, 415)
        self.assertFalse(self.g.processes)
    async def test_frame_access_and_staleness(self):
        frame = self.root / "frames/box.jpg"
        frame.write_bytes(b"\xff\xd8example\xff\xd9")
        self.assertEqual((await self.client.get("/api/frame/box")).status, 401)
        await self.login()
        r = await self.client.get("/api/frame/box")
        self.assertEqual(r.status, 200)
        self.assertEqual(r.headers["Content-Type"], "image/jpeg")
        self.assertIn("X-Frame-Id", r.headers)
        os.utime(frame, (time.time()-20, time.time()-20))
        self.assertEqual((await self.client.get("/api/frame/box")).status, 503)
        self.assertEqual((await self.client.get("/api/frame/secret")).status, 404)
    async def test_only_allowlisted_operations(self):
        await self.login()
        r = await self.client.post("/api/module", json={"action": "bash -c whoami"})
        self.assertEqual(r.status, 400)
        r = await self.client.post("/api/module", json={"action": "stop"})
        self.assertEqual(r.status, 400)
        self.assertFalse(self.g.processes)
        r = await self.client.post("/api/record", json={"action": "start", "topics": ["--all"]})
        self.assertEqual(r.status, 400)
    async def test_readonly_topic_explorer(self):
        await self.login()
        r = await self.client.post("/api/watch", json={"topic": "/demo", "enabled": True})
        self.assertEqual(r.status, 200)
        self.assertTrue(self.ros.watching)
        r = await self.client.get("/api/sample?topic=/demo")
        self.assertEqual((await r.json())["message"]["data"], "<script>alert(1)</script>")
        r = await self.client.post("/api/watch", json={"topic": "/missing"})
        self.assertEqual(r.status, 400)
        self.assertEqual((await self.client.post("/api/publish", json={})).status, 404)
    async def test_parameters_and_logout(self):
        await self.login()
        r = await self.client.post("/api/parameter", json={"node": "/camera", "name": "gain", "value": 20})
        self.assertEqual((await r.json())["parameter"]["value"], 20)
        r = await self.client.post("/api/parameter", json={"node": "/camera", "name": "motion_enable", "value": True})
        self.assertEqual(r.status, 400)
        await self.client.post("/api/logout", json={})
        self.assertEqual((await self.client.get("/api/logs")).status, 401)
    async def test_login_rate_limit(self):
        for _ in range(10):
            self.assertEqual((await self.client.post("/api/login", json={"token": "bad"})).status, 401)
        self.assertEqual((await self.client.post("/api/login", json={"token": "bad"})).status, 429)
    async def test_managed_process_and_log_capture(self):
        (self.root / "scripts").mkdir()
        (self.root / "scripts/b54_all_vision.sh").write_text("echo mobile-test-started\n")
        await self.login()
        r = await self.client.post("/api/module", json={"action": "start"})
        self.assertEqual(r.status, 200)
        await asyncio.wait_for(self.g.processes["vision"].wait(), 3)
        for _ in range(20):
            if any("mobile-test-started" in v["message"] for v in self.g.logs):
                break
            await asyncio.sleep(.02)
        self.assertTrue(any("mobile-test-started" in v["message"] for v in self.g.logs))

class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        for path, (before, after) in ANCHORS.items():
            target = self.root / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text("// fixture\nvoid draw(){" + before + "}\n")
        for path in (BASE + "/CMakeLists.txt", "nvwa_optical_tag/CMakeLists.txt"):
            (self.root / path).write_text("find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui)\n")
    def tearDown(self):
        self.temp.cleanup()
    def test_install_idempotence_and_exact_restore(self):
        original = {str(p.relative_to(self.root)): p.read_bytes() for p in self.root.rglob("*") if p.is_file()}
        changes = plan(self.root)
        self.assertEqual(len(changes), 7)
        backup = apply(self.root, changes)
        self.assertEqual(plan(self.root), {})
        restore(self.root, backup)
        for relative, data in original.items():
            self.assertEqual((self.root / relative).read_bytes(), data)
        self.assertFalse((self.root / BASE / "src/nvwa_mobile_preview.hpp").exists())
    def test_refuse_changed_anchor_before_any_edit(self):
        path = self.root / next(iter(ANCHORS))
        path.write_text("void new_ui(){}\n")
        with self.assertRaises(ValueError):
            plan(self.root)
        self.assertFalse((self.root / ".nvwa-mobile-backups").exists())
    def test_apply_refuses_edit_after_plan(self):
        changes = plan(self.root)
        path = self.root / next(iter(ANCHORS))
        path.write_text(path.read_text() + "// edit made after planning\n")
        with self.assertRaises(ValueError):
            apply(self.root, changes)
        self.assertIn("edit made after planning", path.read_text())
        self.assertFalse((self.root / ".nvwa-mobile-backups").exists())
    def test_restore_never_overwrites_later_changes(self):
        backup = apply(self.root, plan(self.root))
        path = self.root / next(iter(ANCHORS))
        path.write_text(path.read_text() + "// newer user edit\n")
        with self.assertRaises(ValueError):
            restore(self.root, backup)
        self.assertIn("newer user edit", path.read_text())
    def test_current_repository_anchors(self):
        repo = Path(__file__).resolve().parents[3]
        if not (repo / BASE).exists():
            self.skipTest("standalone package")
        changes = plan(repo)
        self.assertEqual(len(changes), 7)

class DataTests(unittest.TestCase):
    def test_binary_buffers_are_not_expanded(self):
        class Image:
            data = bytes(1024 * 1024)
            width = 640
            def get_fields_and_field_types(self):
                return {"data": "sequence", "width": "int"}
        s = summary(Image())
        self.assertEqual(s["data"]["length"], 1024*1024)
        self.assertEqual(s["width"], 640)
        self.assertLess(len(str(s)), 200)
    def test_finite_json_and_parameter_allowlist(self):
        self.assertEqual(clean({"v": float("nan"), "other": [float("inf")]}), {"v": None, "other": [None]})
        self.assertTrue(Ros.permitted("rgb_camera.exposure"))
        self.assertFalse(Ros.permitted("motor.enable"))

if __name__ == "__main__":
    unittest.main()
