"""Real Chromium smoke test; runs independently of ROS and hardware."""
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
from urllib.request import urlopen
from playwright.sync_api import sync_playwright, expect

ROOT = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as directory:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    env = dict(os.environ, NVWA_WEB_TOKEN="browser-test-only-token")
    process = subprocess.Popen([sys.executable, str(ROOT / "server.py"), "--host", "127.0.0.1",
                                "--port", str(port), "--preview-dir", directory], env=env,
                               stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    url = f"http://127.0.0.1:{port}"
    try:
        for _ in range(100):
            try:
                with urlopen(url + "/api/health", timeout=1):
                    break
            except OSError:
                if process.poll() is not None:
                    raise RuntimeError(process.stderr.read().decode())
                time.sleep(.1)
        else:
            raise RuntimeError("gateway did not start")
        with sync_playwright() as p:
            browser = p.chromium.launch()
            page = browser.new_page(viewport={"width": 390, "height": 844}, is_mobile=True, has_touch=True)
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto(url)
            expect(page.locator("#bannerText")).to_contain_text("尚未登录")
            assert page.locator("#frame").is_hidden()
            assert page.locator("#topicMetric").inner_text() == "—"
            page.locator("#connectButton").click()
            page.locator("#token").fill("browser-test-only-token")
            page.locator("#submitConnect").click()
            expect(page.locator("#connection")).to_have_text("已连接")
            assert page.locator("#ros").inner_text() == "未加载"
            page.locator('.mobile-nav [data-page="control"]').click()
            assert page.locator("#startVision").is_disabled()
            assert page.locator("#stopVision").is_disabled()
            page.locator("#connectButton").click()
            page.locator("#logout").click()
            page.locator("#demoButton").click()
            page.locator('.mobile-nav [data-page="vision"]').click()
            assert page.locator("#demoCanvas").is_visible()
            assert "非实机" in page.locator("#frameHint").inner_text()
            page.locator('[data-channel="aux"]').click()
            assert "AUX" in page.locator("#cameraCaption").inner_text()
            page.locator("#expand").click()
            expect(page.locator("#cameraPanel")).to_have_class("panel camera expanded")
            page.locator("#expand").click()
            page.locator('.mobile-nav [data-page="control"]').click()
            page.locator("#startVision").click()
            assert page.locator("#stopVision").is_enabled()
            page.locator("#stopVision").click()
            assert page.locator("#startVision").is_enabled()
            page.locator("#nodes").select_option("/br/wrist")
            page.locator("#loadParams").click()
            assert page.locator(".param-row").count() == 3
            page.locator('.mobile-nav [data-page="topics"]').click()
            page.locator("#topicSearch").fill("imu")
            assert page.locator(".topic-row").count() == 1
            page.get_by_role("button", name="查看消息", exact=True).click()
            assert "演示消息" in page.locator("#messageBody").inner_text()
            for panel in page.locator(".page.active .panel").all():
                box = panel.bounding_box()
                assert box["x"] >= -1 and box["x"] + box["width"] <= page.viewport_size["width"] + 1
            page.set_viewport_size({"width": 1440, "height": 1000})
            page.locator('.sidebar [data-page="vision"]').click()
            assert page.locator(".sidebar").is_visible()
            for panel in page.locator(".page.active .panel").all():
                box = panel.bounding_box()
                assert box["x"] >= -1 and box["x"] + box["width"] <= page.viewport_size["width"] + 1
            assert not errors, errors
            browser.close()
        print("PASS mobile/desktop layout, auth, demo separation, viewer controls, topics and parameters")
    finally:
        process.terminate()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
