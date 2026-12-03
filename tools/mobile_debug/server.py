#!/usr/bin/env python3
"""Local-only NVWA debug gateway. Same-origin UI; read-only ROS topic explorer."""
import argparse
import asyncio
import contextlib
from collections import deque
import hashlib
import hmac
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import threading
import time
from aiohttp import web

ROOT = Path(__file__).resolve().parent
PROFILES = {
    "b56-three": ["bash", "scripts/b56.sh", "run", "three"],
    "b56-all": ["bash", "scripts/b56.sh", "run-all", "three"],
    "b54-all": ["bash", "scripts/b54_all_vision.sh"],
}
CAMERA_TOPICS = ("/br/wrist/color/image_raw", "/br/rgb_only/image_raw")

def clean(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    return value

def summary(value, depth=0):
    """Bounded metadata: never turn image/pointcloud buffers into megabytes of JSON."""
    if depth > 6:
        return "<truncated>"
    if hasattr(value, "get_fields_and_field_types"):
        result = {}
        for key in value.get_fields_and_field_types():
            item = getattr(value, key)
            if key == "data" and not isinstance(item, (str, bool, int, float)):
                result[key] = {"length": len(item), "note": "binary data omitted"}
            else:
                result[key] = summary(item, depth + 1)
        return result
    if isinstance(value, str):
        return value[:2000]
    if isinstance(value, (bool, int, float)) or value is None:
        return clean(value)
    if hasattr(value, "__len__"):
        result = [summary(v, depth + 1) for v in value[:24]]
        if len(value) > 24:
            result.append({"truncated": len(value) - 24})
        return result
    return str(value)[:200]

class Ros:
    def __init__(self, domain):
        self.available = False
        self.error = ""
        self.node = None
        self.executor = None
        self.lock = threading.RLock()
        self.subscriptions = {}
        self.samples = {}
        self.started = time.monotonic()
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            rclpy.init(args=[])
            self.rclpy = rclpy
            self.node = rclpy.create_node("nvwa_mobile_debug")
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            self.thread = threading.Thread(target=self.executor.spin, daemon=True)
            self.thread.start()
            self.available = True
        except Exception as exc:
            self.error = "ROS 2 未连接：" + str(exc)

    def graph(self):
        if not self.available:
            return {"nodes": [], "topics": [], "camera_active": False}
        now = time.monotonic()
        topics = []
        for name, types in sorted(self.node.get_topic_names_and_types()):
            with self.lock:
                state = self.samples.get(name)
                ticks = list(state["ticks"]) if state else []
                age = now - state["last"] if state and state["last"] else None
                watching = name in self.subscriptions
            hz = None
            if len(ticks) > 1 and age is not None and age < 3 and ticks[-1] > ticks[0]:
                hz = round((len(ticks) - 1) / (ticks[-1] - ticks[0]), 1)
            topics.append({"name": name, "types": types, "publishers": self.node.count_publishers(name),
                           "watching": watching, "hz": hz, "age": age})
        nodes = sorted({ns.rstrip("/") + "/" + name for name, ns in self.node.get_node_names_and_namespaces()
                        if name != "nvwa_mobile_debug"})
        return {"nodes": nodes, "topics": topics,
                "camera_active": any(t["name"] in CAMERA_TOPICS and t["publishers"] for t in topics)}

    def watch(self, name, enabled=True):
        if not self.available:
            raise ValueError(self.error)
        with self.lock:
            if not enabled:
                sub = self.subscriptions.pop(name, None)
                self.samples.pop(name, None)
                if sub:
                    self.node.destroy_subscription(sub)
                return
            if name in self.subscriptions:
                return
            if len(self.subscriptions) >= 8:
                raise ValueError("最多订阅 8 个话题，请先取消一个")
            types = dict(self.node.get_topic_names_and_types()).get(name, [])
            if len(types) != 1:
                raise ValueError("话题不存在或类型不唯一")
            from rosidl_runtime_py.utilities import get_message
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            cls = get_message(types[0])
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            state = {"ticks": deque(maxlen=120), "last": None, "message": None, "converted": 0}
            self.samples[name] = state
            def receive(msg):
                now = time.monotonic()
                with self.lock:
                    state["ticks"].append(now)
                    state["last"] = now
                    if now - state["converted"] > .5:
                        state["message"] = summary(msg)
                        state["converted"] = now
            self.subscriptions[name] = self.node.create_subscription(cls, name, receive, qos)

    def sample(self, name):
        with self.lock:
            value = self.samples.get(name)
            if not value:
                return {"message": None, "age": None}
            return {"message": value["message"],
                    "age": time.monotonic() - value["last"] if value["last"] else None}

    async def call(self, client, request):
        if not await asyncio.to_thread(client.wait_for_service, timeout_sec=1):
            raise ValueError("节点服务不可用")
        future = client.call_async(request)
        deadline = time.monotonic() + 4
        while not future.done():
            if time.monotonic() > deadline:
                future.cancel()
                raise ValueError("服务超时；操作结果不确定，请重新读取")
            await asyncio.sleep(.02)
        return future.result()

    @staticmethod
    def permitted(name):
        return name.split(".")[-1] in {"exposure", "gain", "enable_auto_exposure", "auto_exposure"}

    async def parameters(self, node):
        if not self.available or node not in self.graph()["nodes"]:
            raise ValueError("节点不存在")
        from rcl_interfaces.srv import ListParameters, GetParameters, DescribeParameters
        clients = []
        try:
            c = self.node.create_client(ListParameters, node + "/list_parameters")
            clients.append(c)
            req = ListParameters.Request()
            req.depth = 10
            names = [n for n in (await self.call(c, req)).result.names if self.permitted(n)][:40]
            if not names:
                return []
            c = self.node.create_client(GetParameters, node + "/get_parameters")
            clients.append(c)
            req = GetParameters.Request()
            req.names = names
            values = (await self.call(c, req)).values
            c = self.node.create_client(DescribeParameters, node + "/describe_parameters")
            clients.append(c)
            req = DescribeParameters.Request()
            req.names = names
            descriptors = (await self.call(c, req)).descriptors
            result = []
            for name, value, desc in zip(names, values, descriptors):
                if value.type not in (1, 2, 3):
                    continue
                v = value.bool_value if value.type == 1 else value.integer_value if value.type == 2 else value.double_value
                result.append({"name": name, "type": value.type, "value": v, "read_only": desc.read_only,
                               "description": desc.description, "integer_range": summary(desc.integer_range),
                               "floating_point_range": summary(desc.floating_point_range)})
            return result
        finally:
            for c in clients:
                self.node.destroy_client(c)

    async def set_parameter(self, node, name, value):
        p = next((p for p in await self.parameters(node) if p["name"] == name), None)
        if not p or p["read_only"]:
            raise ValueError("参数不在允许范围内，或驱动声明为只读")
        kind = p["type"]
        if kind == 1 and type(value) is not bool:
            raise ValueError("需要布尔值")
        if kind == 2 and type(value) is not int:
            raise ValueError("需要整数")
        if kind == 3 and (type(value) not in (int, float) or not math.isfinite(value)):
            raise ValueError("需要有限数值")
        from rcl_interfaces.srv import SetParametersAtomically
        from rcl_interfaces.msg import Parameter
        param = Parameter()
        param.name = name
        param.value.type = kind
        setattr(param.value, {1: "bool_value", 2: "integer_value", 3: "double_value"}[kind],
                float(value) if kind == 3 else value)
        client = self.node.create_client(SetParametersAtomically, node + "/set_parameters_atomically")
        try:
            request = SetParametersAtomically.Request()
            request.parameters = [param]
            result = (await self.call(client, request)).result
            if not result.successful:
                raise ValueError(result.reason or "驱动拒绝修改")
        finally:
            self.node.destroy_client(client)
        return next((p for p in await self.parameters(node) if p["name"] == name), None)

    def close(self):
        if self.executor:
            self.executor.shutdown(timeout_sec=2)
        if self.node:
            self.node.destroy_node()
        if self.available:
            self.rclpy.shutdown()

class Gateway:
    def __init__(self, repo, directory, token, domain=21, profile="b56-three", ros=None):
        self.repo = Path(repo).resolve() if repo else None
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.token_hash = hashlib.sha256(token.encode()).digest()
        self.domain, self.profile = domain, profile
        self.ros = ros if ros is not None else Ros(domain)
        self.sessions, self.failures = {}, {}
        self.logs = deque(maxlen=400)
        self.sequence = 0
        self.metrics = {}
        self.previous_cpu = None
        self.processes = {}
        self.monitors = set()
        self.lock = asyncio.Lock()
        self.recording = None
        self.background = None
        self.log("info", "网关已启动；未连接时不展示模拟设备数据")

    def log(self, level, message):
        self.sequence += 1
        self.logs.append({"id": self.sequence, "time": time.strftime("%H:%M:%S"),
                          "level": level, "message": str(message)[:2000]})

    def auth(self, request):
        sid = request.cookies.get("nvwa_session", "")
        if self.sessions.get(sid, 0) > time.monotonic():
            return True
        self.sessions.pop(sid, None)
        return False

    def channels(self):
        result = []
        for name in ("box", "aux"):
            try:
                stat = (self.directory / (name + ".jpg")).stat()
                age = max(0, time.time() - stat.st_mtime)
                live = age < 3 and 0 < stat.st_size < 8 * 1024 * 1024
                stamp = str(stat.st_mtime_ns)
            except OSError:
                age, live, stamp = None, False, None
            result.append({"id": name, "live": live, "age": age, "stamp": stamp})
        return result

    async def state(self):
        graph = await asyncio.to_thread(self.ros.graph)
        return {"mode": "live", "domain": self.domain, "profile": self.profile,
                "ros": {"available": self.ros.available, "error": self.ros.error, **graph},
                "channels": self.channels(), "metrics": self.metrics,
                "vision": self.running("vision"), "recording": self.recording,
                "can_start": self.repo is not None and self.ros.available,
                "logs": list(self.logs)[-100:]}

    def running(self, key):
        p = self.processes.get(key)
        return p is not None and p.returncode is None

    async def spawn(self, key, args, env=None):
        process = await asyncio.create_subprocess_exec(*args, cwd=self.repo, env=env,
                    stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
                    start_new_session=True, limit=256 * 1024)
        self.processes[key] = process
        async def monitor():
            try:
                while True:
                    line = await process.stdout.readline()
                    if not line:
                        break
                    self.log("info", "[" + key + "] " + line.decode(errors="replace").rstrip())
                code = await process.wait()
                self.log("info" if code == 0 else "warn", f"{key} 退出：{code}")
            except ValueError:
                self.log("error", key + " 日志行过长；正在停止进程")
                await self.stop(key)
            finally:
                if key == "bag" and self.processes.get(key) is process:
                    self.recording = None
        task = asyncio.create_task(monitor())
        self.monitors.add(task)
        task.add_done_callback(self.monitors.discard)

    async def stop(self, key):
        process = self.processes.get(key)
        if not process or process.returncode is not None:
            return
        for sig, seconds in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
            with contextlib.suppress(ProcessLookupError):
                os.killpg(process.pid, sig)
            try:
                await asyncio.wait_for(process.wait(), seconds)
                break
            except asyncio.TimeoutError:
                continue

    async def module(self, action):
        async with self.lock:
            if action == "stop":
                if not self.running("vision"):
                    raise ValueError("没有由本网页启动的视觉进程")
                await self.stop("vision")
                return "停止请求已执行，请核对话题与画面"
            if action != "start":
                raise ValueError("未知操作")
            if not self.repo or not self.ros.available:
                raise ValueError("需要有效工作区和 ROS 2 环境")
            if self.running("vision"):
                raise ValueError("已在运行")
            if time.monotonic() - self.ros.started < 3:
                raise ValueError("ROS 正在发现节点，请稍后重试")
            if (await asyncio.to_thread(self.ros.graph))["camera_active"]:
                raise ValueError("相机已在其他流程运行，请先在原终端停止")
            command = PROFILES[self.profile]
            if not (self.repo / command[1]).is_file():
                raise ValueError("工作区缺少启动脚本")
            if self.profile.startswith("b56"):
                proc = await asyncio.create_subprocess_exec("git", "branch", "--show-current",
                           cwd=self.repo, stdout=asyncio.subprocess.PIPE)
                out, _ = await proc.communicate()
                if out.decode().strip() != "b56-r9-three-models":
                    raise ValueError("B56 原启动器要求工作区分支为 b56-r9-three-models；请用 --repo 指向原 B56 工作区")
            env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain), NVWA_WEB_PREVIEW_DIR=str(self.directory))
            await self.spawn("vision", command, env)
            self.log("info", "视觉启动请求已发出，等待实际输出")
            return "启动请求已发出"

    async def record(self, action, topics):
        async with self.lock:
            if action == "stop":
                if not self.running("bag"):
                    raise ValueError("当前未录制")
                await self.stop("bag")
                self.recording = None
                return "录制已停止，文件保存在电脑"
            if action != "start":
                raise ValueError("未知操作")
            if self.running("bag"):
                raise ValueError("已在录制")
            if not self.repo or not self.ros.available:
                raise ValueError("需要 ROS 2 和工作区")
            known = {t["name"] for t in (await asyncio.to_thread(self.ros.graph))["topics"]}
            if (not isinstance(topics, list) or not 1 <= len(topics) <= 8
                    or any(not isinstance(t, str) or t not in known for t in topics)):
                raise ValueError("请选择 1–8 个存在的话题")
            directory = self.repo / "logs" / "mobile_bags" / (time.strftime("%Y%m%d_%H%M%S") + "_" + secrets.token_hex(2))
            directory.parent.mkdir(parents=True, exist_ok=True)
            await self.spawn("bag", ["ros2", "bag", "record", "-o", str(directory), *topics])
            self.recording = {"path": str(directory), "topics": topics}
            return "录制请求已发出，请查看日志确认"

    def measure(self):
        data = {"cpu": None, "memory": None, "gpu": None}
        with open("/proc/stat") as f:
            nums = [int(n) for n in f.readline().split()[1:9]]
        total, idle = sum(nums), nums[3] + nums[4]
        if self.previous_cpu:
            dt = total - self.previous_cpu[0]
            data["cpu"] = round(100 * (1 - (idle - self.previous_cpu[1]) / dt), 1) if dt else 0
        self.previous_cpu = total, idle
        with open("/proc/meminfo") as f:
            mem = {line.split(":")[0]: int(line.split()[1]) for line in f}
        data["memory"] = {"used_gb": round((mem["MemTotal"] - mem["MemAvailable"]) / 1024**2, 1),
                          "total_gb": round(mem["MemTotal"] / 1024**2, 1)}
        try:
            p = subprocess.run(["nvidia-smi", "--query-gpu=name,utilization.gpu,memory.used,memory.total,temperature.gpu",
                                "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=2)
            name, util, used, total, temp = p.stdout.splitlines()[0].split(", ")
            data["gpu"] = {"name": name, "utilization": float(util), "used_mb": float(used),
                           "total_mb": float(total), "temperature": float(temp)}
        except (OSError, subprocess.TimeoutExpired, ValueError, IndexError):
            pass
        return data

    async def measure_loop(self):
        while True:
            try:
                self.metrics = await asyncio.to_thread(self.measure)
            except Exception as exc:
                self.metrics = {"error": str(exc)}
            await asyncio.sleep(3)

    async def close(self, app):
        if self.background:
            self.background.cancel()
            await asyncio.gather(self.background, return_exceptions=True)
        await self.stop("bag")
        await self.stop("vision")
        for task in list(self.monitors):
            task.cancel()
        await asyncio.gather(*self.monitors, return_exceptions=True)
        await asyncio.to_thread(self.ros.close)

def create_app(g):
    @web.middleware
    async def security(request, handler):
        if request.method == "POST":
            origin = request.headers.get("Origin")
            if origin and origin != f"{request.scheme}://{request.host}":
                raise web.HTTPForbidden(text="跨站请求被拒绝")
            if request.content_type != "application/json":
                raise web.HTTPUnsupportedMediaType(text="需要 JSON")
        if request.path.startswith("/api/") and request.path not in ("/api/health", "/api/login") and not g.auth(request):
            raise web.HTTPUnauthorized(text="请先输入连接码")
        try:
            response = await handler(request)
        except (ValueError, TypeError, KeyError) as exc:
            response = web.json_response({"error": str(exc)}, status=400)
        except web.HTTPException:
            raise
        except Exception as exc:
            g.log("error", str(exc))
            response = web.json_response({"error": "操作失败，请查看日志"}, status=500)
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Referrer-Policy"] = "no-referrer"
        response.headers["Content-Security-Policy"] = ("default-src 'self'; script-src 'self'; style-src 'self'; "
            "img-src 'self' blob: data:; connect-src 'self'; frame-ancestors 'none'; object-src 'none'; base-uri 'self'")
        return response
    app = web.Application(middlewares=[security], client_max_size=16384)
    async def body(r):
        d = await r.json()
        if not isinstance(d, dict):
            raise ValueError("需要 JSON 对象")
        return d
    async def health(r):
        return web.json_response({"app": "nvwa-mobile-debug", "authenticated": g.auth(r)})
    async def login(r):
        now, address = time.monotonic(), r.remote or ""
        g.failures = {k: v for k, v in g.failures.items() if v[1] > now}
        count, expiry = g.failures.get(address, (0, now + 60))
        if count >= 10:
            raise web.HTTPTooManyRequests(text="尝试过多，请一分钟后重试")
        token = (await body(r)).get("token", "")
        if not isinstance(token, str) or not hmac.compare_digest(hashlib.sha256(token.encode()).digest(), g.token_hash):
            g.failures[address] = count + 1, expiry
            raise web.HTTPUnauthorized(text="连接码不正确")
        g.failures.pop(address, None)
        g.sessions = {k: v for k, v in g.sessions.items() if v > now}
        if len(g.sessions) >= 32:
            g.sessions.pop(next(iter(g.sessions)))
        sid = secrets.token_urlsafe(32)
        g.sessions[sid] = now + 12 * 3600
        result = web.json_response({"ok": True})
        result.set_cookie("nvwa_session", sid, httponly=True, samesite="Strict", secure=r.secure,
                          max_age=12 * 3600, path="/")
        return result
    async def logout(r):
        g.sessions.pop(r.cookies.get("nvwa_session", ""), None)
        result = web.json_response({"ok": True})
        result.del_cookie("nvwa_session")
        return result
    async def state(r):
        return web.json_response(clean(await g.state()))
    async def frame(r):
        key = r.match_info["key"]
        if key not in ("box", "aux"):
            raise web.HTTPNotFound()
        channel = next(c for c in g.channels() if c["id"] == key)
        if not channel["live"]:
            raise web.HTTPServiceUnavailable(text="画面未更新")
        data = await asyncio.to_thread((g.directory / (key + ".jpg")).read_bytes)
        if len(data) > 8 * 1024 * 1024:
            raise ValueError("画面过大")
        return web.Response(body=data, content_type="image/jpeg", headers={"X-Frame-Id": channel["stamp"]})
    async def watch(r):
        d = await body(r)
        if not isinstance(d.get("topic"), str) or type(d.get("enabled", True)) is not bool:
            raise ValueError("参数格式错误")
        await asyncio.to_thread(g.ros.watch, d["topic"], d.get("enabled", True))
        return web.json_response({"ok": True})
    async def sample(r):
        return web.json_response(clean(g.ros.sample(r.query.get("topic", ""))))
    async def params(r):
        return web.json_response(clean(await g.ros.parameters(r.query.get("node", ""))))
    async def parameter(r):
        d = await body(r)
        if not isinstance(d.get("node"), str) or not isinstance(d.get("name"), str):
            raise ValueError("请选择节点和参数")
        result = await g.ros.set_parameter(d["node"], d["name"], d.get("value"))
        g.log("info", "修改参数 " + d["node"] + "/" + d["name"])
        return web.json_response(clean({"parameter": result}))
    async def module(r):
        return web.json_response({"message": await g.module((await body(r)).get("action"))})
    async def record(r):
        d = await body(r)
        return web.json_response({"message": await g.record(d.get("action"), d.get("topics"))})
    async def logs(r):
        return web.Response(text="\n".join(f'{v["time"]} [{v["level"]}] {v["message"]}' for v in g.logs),
                            content_type="text/plain", headers={"Content-Disposition": 'attachment; filename="nvwa-debug.log"'})
    app.router.add_get("/api/health", health)
    app.router.add_post("/api/login", login)
    app.router.add_post("/api/logout", logout)
    app.router.add_get("/api/state", state)
    app.router.add_get("/api/frame/{key}", frame)
    app.router.add_post("/api/watch", watch)
    app.router.add_get("/api/sample", sample)
    app.router.add_get("/api/parameters", params)
    app.router.add_post("/api/parameter", parameter)
    app.router.add_post("/api/module", module)
    app.router.add_post("/api/record", record)
    app.router.add_get("/api/logs", logs)
    for url, filename in (("/", "index.html"), ("/app.js", "app.js"), ("/style.css", "style.css"),
                           ("/icon.svg", "icon.svg"), ("/manifest.webmanifest", "manifest.webmanifest")):
        async def asset(r, name=filename):
            return web.FileResponse(ROOT / "web" / name)
        app.router.add_get(url, asset)
    async def startup(app):
        g.background = asyncio.create_task(g.measure_loop())
    app.on_startup.append(startup)
    app.on_cleanup.append(g.close)
    return app

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--repo")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--domain", type=int, default=int(os.environ.get("ROS_DOMAIN_ID", "21")))
    p.add_argument("--profile", choices=PROFILES, default="b56-three")
    p.add_argument("--preview-dir", default=f"/dev/shm/nvwa-web-debug-{os.getuid()}")
    args = p.parse_args()
    if not 0 <= args.domain <= 232:
        p.error("ROS_DOMAIN_ID 必须为 0–232")
    token = os.environ.get("NVWA_WEB_TOKEN") or secrets.token_urlsafe(18)
    g = Gateway(args.repo, args.preview_dir, token, args.domain, args.profile)
    print(f"\n手机打开 http://电脑局域网IP:{args.port}\n连接码：{token}\n", flush=True)
    web.run_app(create_app(g), host=args.host, port=args.port, access_log=None, shutdown_timeout=4)

if __name__ == "__main__":
    main()
