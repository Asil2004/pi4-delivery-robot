# -*- coding: utf-8 -*-
"""Offline unit tests for street_robot Python relay server, SQLite store, and Telegram client.

Runs with stdlib unittest + FastAPI ASGI invocation (no pytest / httpx / requests required).
"""
import asyncio
import base64
import json
import os
import shutil
import sys
import tempfile
import time
import unittest
from pathlib import Path
from urllib.parse import urlsplit

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from server import create_app  # noqa: E402
from telegram_client import TelegramNotifier  # noqa: E402


async def asgi_call(app, method: str, path: str, body: dict | None = None, headers: dict | None = None):
    """Minimal pure-stdlib ASGI request caller for FastAPI apps."""
    parts = urlsplit(path)
    raw_body = json.dumps(body).encode("utf-8") if body is not None else b""
    req_headers = []
    if body is not None:
        req_headers.append((b"content-type", b"application/json"))
    for k, v in (headers or {}).items():
        req_headers.append((k.lower().encode("latin-1"), str(v).encode("latin-1")))
    req_headers.append((b"content-length", str(len(raw_body)).encode("latin-1")))

    scope = {
        "type": "http",
        "asgi": {"version": "3.0"},
        "http_version": "1.1",
        "method": method.upper(),
        "scheme": "https",
        "path": parts.path,
        "raw_path": parts.path.encode("utf-8"),
        "query_string": parts.query.encode("utf-8"),
        "headers": req_headers,
        "client": ("127.0.0.1", 12345),
        "server": ("testserver", 443),
    }

    sent = False
    done_event = asyncio.Event()

    async def receive():
        nonlocal sent
        if not sent:
            sent = True
            return {"type": "http.request", "body": raw_body, "more_body": False}
        await done_event.wait()
        return {"type": "http.disconnect"}

    status_code = 0
    resp_headers = {}
    chunks = []

    async def send(event):
        nonlocal status_code
        if event["type"] == "http.response.start":
            status_code = event["status"]
            for k, v in event.get("headers", []):
                resp_headers[k.decode("latin-1").lower()] = v.decode("latin-1")
        elif event["type"] == "http.response.body":
            chunks.append(event.get("body", b""))
            if not event.get("more_body", False):
                done_event.set()

    await app(scope, receive, send)
    done_event.set()
    return status_code, resp_headers, b"".join(chunks)


class StreetRobotServerTests(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix="street_robot_test_")
        self.cfg_path = os.path.join(self.tmpdir, "config.local.json")
        self.data_dir = os.path.join(self.tmpdir, "data")
        self.tg_calls = []

        def fake_opener(req, timeout):
            self.tg_calls.append(
                {
                    "url": req.full_url,
                    "method": req.get_method(),
                    "content_type": req.headers.get("Content-type", ""),
                    "data": req.data or b"",
                    "timeout": timeout,
                }
            )
            return json.dumps({"ok": True, "result": {"message_id": 100 + len(self.tg_calls)}}).encode("utf-8")

        self.notifier = TelegramNotifier(opener=fake_opener)
        self.app = create_app(
            data_dir=self.data_dir,
            config_path=self.cfg_path,
            notifier=self.notifier,
            sync_telegram=True,
        )

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def call(self, method, path, body=None, headers=None):
        return asyncio.run(asgi_call(self.app, method, path, body=body, headers=headers))

    def test_config_masking_and_auth_enforcement(self):
        code, _, raw = self.call(
            "POST",
            "/api/config",
            {
                "robot_id": "car-uz-1",
                "auth_token": "secret123",
                "tg_bot_token": "999888:ABCDEF_SECRET",
                "tg_chat_id": "-100123456",
                "supabase_url": "https://demo.supabase.co",
                "supabase_key": "sb_secret_KEY_VALUE",
                "litter_min_conf": 0.99,  # should clamp to 0.95
            },
        )
        self.assertEqual(code, 200)
        data = json.loads(raw)
        self.assertTrue(data["config"]["has_tg_token"])
        self.assertTrue(data["config"]["has_supabase"])
        self.assertEqual(data["config"]["litter_min_conf"], 0.95)
        self.assertNotIn("ABCDEF_SECRET", raw.decode("utf-8"))
        self.assertNotIn("sb_secret_KEY_VALUE", raw.decode("utf-8"))

        # Missing/bad token must be rejected (401)
        code_bad, _, _ = self.call("GET", "/api/config", headers={"X-Auth-Token": "wrong"})
        self.assertEqual(code_bad, 401)

        # Valid token passes and NEVER exposes raw tg_bot_token or supabase_key
        code_ok, _, raw_ok = self.call("GET", "/api/config", headers={"X-Auth-Token": "secret123"})
        self.assertEqual(code_ok, 200)
        cfg = json.loads(raw_ok)
        self.assertTrue(cfg["has_tg_token"])
        self.assertTrue(cfg["has_supabase"])
        self.assertEqual(cfg["tg_chat_id"], "-100123456")
        self.assertEqual(cfg["supabase_url"], "https://demo.supabase.co")
        self.assertNotIn("tg_bot_token", cfg)
        self.assertNotIn("supabase_key", cfg)

    def test_route_persistence(self):
        wps = [
            {"lat": 41.31108, "lon": 69.24056, "name": "A"},
            {"lat": 41.31140, "lon": 69.24095, "name": "B"},
        ]
        code, _, _ = self.call("POST", "/api/operator/route", {"robot_id": "robot-1", "waypoints": wps})
        self.assertEqual(code, 200)

        code2, _, raw2 = self.call("GET", "/api/route?robot_id=robot-1")
        self.assertEqual(code2, 200)
        route = json.loads(raw2)["route"]
        self.assertEqual(len(route["waypoints"]), 2)
        self.assertAlmostEqual(route["waypoints"][1]["lat"], 41.31140, places=5)

    def test_litter_idempotency_sqlite_geojson_and_telegram(self):
        # Configure Telegram credentials
        self.call(
            "POST",
            "/api/config",
            {"tg_bot_token": "123456:FAKE_TOKEN", "tg_chat_id": "777888"},
        )
        fake_jpeg = b"\xff\xd8\xff\xe0\x00\x10JFIF" + b"\x00" * 64 + b"\xff\xd9"
        payload = {
            "id": "lit_test_001",
            "robot_id": "robot-1",
            "lat": 41.311234,
            "lon": 69.240789,
            "accuracy_m": 2.4,
            "heading_deg": 88.0,
            "label": "bottle",
            "confidence": 0.91,
            "source": "coco",
            "timestamp": time.time() * 1000.0,
            "image_b64": "data:image/jpeg;base64," + base64.b64encode(fake_jpeg).decode("ascii"),
        }
        code, _, raw = self.call("POST", "/api/litter/report", payload)
        self.assertEqual(code, 200)
        res = json.loads(raw)
        self.assertFalse(res["duplicate"])
        self.assertTrue(res["report"]["tg_sent"])

        # Verify Telegram received BOTH sendPhoto (multipart) and sendLocation
        self.assertEqual(len(self.tg_calls), 2)
        self.assertTrue(self.tg_calls[0]["url"].endswith("/sendPhoto"))
        self.assertIn("multipart/form-data", self.tg_calls[0]["content_type"])
        photo_body = self.tg_calls[0]["data"]
        self.assertIn(b"41.311234, 69.240789", photo_body)
        self.assertIn(b"maps.google.com/?q=41.311234,69.240789", photo_body)
        self.assertIn(fake_jpeg, photo_body)

        self.assertTrue(self.tg_calls[1]["url"].endswith("/sendLocation"))
        loc_json = json.loads(self.tg_calls[1]["data"].decode("utf-8"))
        self.assertAlmostEqual(loc_json["latitude"], 41.311234, places=6)
        self.assertAlmostEqual(loc_json["longitude"], 69.240789, places=6)

        # Duplicate retry from IndexedDB must NOT resend Telegram or create duplicate DB row
        code_dup, _, raw_dup = self.call("POST", "/api/litter/report", payload)
        self.assertEqual(code_dup, 200)
        self.assertTrue(json.loads(raw_dup)["duplicate"])
        self.assertEqual(len(self.tg_calls), 2)

        # Photo endpoint returns saved JPEG
        pcode, pheaders, pbytes = self.call("GET", "/api/litter/photo/lit_test_001")
        self.assertEqual(pcode, 200)
        self.assertEqual(pheaders["content-type"], "image/jpeg")
        self.assertEqual(pbytes, fake_jpeg)

        # GeoJSON export
        gcode, _, graw = self.call("GET", "/api/litter/export.geojson")
        self.assertEqual(gcode, 200)
        geo = json.loads(graw)
        self.assertEqual(geo["type"], "FeatureCollection")
        self.assertEqual(len(geo["features"]), 1)
        self.assertEqual(geo["features"][0]["geometry"]["coordinates"], [69.240789, 41.311234])

    def test_esp32_fallback_poll_and_staleness(self):
        # Before any bridge poll, health reports bridge offline
        hcode0, _, hraw0 = self.call("GET", "/api/health?robot_id=robot-1")
        self.assertEqual(hcode0, 200)
        self.assertFalse(json.loads(hraw0)["bridge"]["online"])

        # Fast drive endpoint sets command and reports bridge offline before poll
        dcode, _, draw = self.call(
            "POST",
            "/api/robot/drive",
            {"robot_id": "robot-1", "vx": 0.25, "vy": 0.0, "wz": -0.3, "stop": False},
        )
        self.assertEqual(dcode, 200)
        self.assertFalse(json.loads(draw)["bridge_ok"])

        # /api/bridge/poll drives motors and marks bridge online
        code, _, raw = self.call("GET", "/api/bridge/poll?robot_id=robot-1")
        self.assertEqual(code, 200)
        self.assertEqual(raw.decode("utf-8").strip(), "V,0.250,0.000,-0.300")

        hcode1, _, hraw1 = self.call("GET", "/api/health?robot_id=robot-1")
        self.assertEqual(hcode1, 200)
        self.assertTrue(json.loads(hraw1)["bridge"]["online"])

        tcode, _, traw = self.call(
            "POST",
            "/api/robot/telemetry",
            {"robot_id": "robot-1", "state": "NAVIGATING", "vx": 0.20, "vy": 0.0, "wz": 0.0},
        )
        self.assertEqual(tcode, 200)
        self.assertTrue(json.loads(traw)["bridge_ok"])

        # Stale telemetry (> 0.6 s) MUST return STOP on legacy alias too
        time.sleep(0.70)
        code_s, _, raw_s = self.call("GET", "/api/esp32/poll?robot_id=robot-1")
        self.assertEqual(code_s, 200)
        self.assertEqual(raw_s.decode("utf-8").strip(), "STOP")

        # AUX command passes through queue
        self.call("POST", "/api/operator/cmd", {"robot_id": "robot-1", "cmd": "AUX", "ch": 2, "val": 180})
        _, _, raw_aux = self.call("GET", "/api/bridge/poll?robot_id=robot-1")
        self.assertEqual(raw_aux.decode("utf-8").strip(), "AUX,2,180")

    def test_static_pages_and_assets_served(self):
        for route in [
            "/robot",
            "/operator",
            "/manifest.json",
            "/sw.js",
            "/static/js/nav_engine.js",
            "/static/js/mission_fsm.js",
            "/static/js/vision_engine.js",
            "/static/js/offline_queue.js",
            "/static/js/sim_world.js",
        ]:
            code, _, body = self.call("GET", route)
            self.assertEqual(code, 200, f"{route} failed with {code}")
            self.assertGreater(len(body), 50, f"{route} returned empty body")

        # Verify /operator removed Locate Me and uses single-board ESP8266 bridge UI
        _, _, op_html = self.call("GET", "/operator")
        op_text = op_html.decode("utf-8")
        self.assertNotIn("btnLocateMe", op_text)
        self.assertNotIn("bBle", op_text)
        self.assertIn("bBridge", op_text)
        self.assertIn("ESP8266", op_text)
        self.assertIn("btnFocusRobot", op_text)
        self.assertIn("/api/robot/mjpeg", op_text)
        self.assertIn("mt{s}.google.com", op_text)
        self.assertIn("Google Gibrid (Sputnik + Nomlar)", op_text)

    def test_binary_frame_upload_and_latest_frame(self):
        fake_jpeg = b"\xff\xd8\xff\xe0\x00\x10JFIF" + b"\x42" * 64 + b"\xff\xd9"
        # Raw binary POST via ASGI scope
        async def _post_bin():
            scope = {
                "type": "http",
                "asgi": {"version": "3.0"},
                "http_version": "1.1",
                "method": "POST",
                "scheme": "https",
                "path": "/api/robot/frame_bin",
                "raw_path": b"/api/robot/frame_bin",
                "query_string": b"robot_id=robot-1",
                "headers": [
                    (b"content-type", b"image/jpeg"),
                    (b"content-length", str(len(fake_jpeg)).encode("latin-1")),
                ],
                "client": ("127.0.0.1", 12345),
                "server": ("testserver", 443),
            }
            sent = False
            done = asyncio.Event()

            async def receive():
                nonlocal sent
                if not sent:
                    sent = True
                    return {"type": "http.request", "body": fake_jpeg, "more_body": False}
                await done.wait()
                return {"type": "http.disconnect"}

            status_code = 0
            chunks = []

            async def send(ev):
                nonlocal status_code
                if ev["type"] == "http.response.start":
                    status_code = ev["status"]
                elif ev["type"] == "http.response.body":
                    chunks.append(ev.get("body", b""))
                    if not ev.get("more_body", False):
                        done.set()

            await self.app(scope, receive, send)
            done.set()
            return status_code, b"".join(chunks)

        code, raw = asyncio.run(_post_bin())
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(raw)["size"], len(fake_jpeg))

        gcode, gheaders, gbytes = self.call("GET", "/api/robot/latest_frame.jpg?robot_id=robot-1")
        self.assertEqual(gcode, 200)
        self.assertEqual(gheaders["content-type"], "image/jpeg")
        self.assertEqual(gbytes, fake_jpeg)

    def test_store_prune_old_reports_cleans_db_and_photos(self):
        store = self.app.state.store
        for i in range(5):
            store.save_litter_report(
                {
                    "id": f"prune_test_{i}",
                    "robot_id": "robot-1",
                    "created_at": 1000.0 + i,
                    "lat": 41.311,
                    "lon": 69.240,
                    "label": "bottle",
                },
                b"\xff\xd8\xff\xe0" + bytes([i]) * 8 + b"\xff\xd9",
            )
        removed = store.prune_old_reports(max_keep=2)
        self.assertEqual(removed, 3)
        remaining = store.list_litter_reports(limit=20)
        self.assertEqual(len(remaining), 2)
        self.assertEqual([r["id"] for r in remaining], ["prune_test_4", "prune_test_3"])
        self.assertIsNone(store.get_photo_abspath("prune_test_0"))
        self.assertIsNotNone(store.get_photo_abspath("prune_test_4"))


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(StreetRobotServerTests)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if result.wasSuccessful():
        print("ALL TESTS PASSED")
        sys.exit(0)
    sys.exit(1)
