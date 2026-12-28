# -*- coding: utf-8 -*-
"""Street Autonomous Robot Relay Server (FastAPI + SSE + SQLite + Telegram Bot).

Uses ONLY installed packages (fastapi, uvicorn, starlette) and Python stdlib.
No websockets / python-multipart / requests / httpx dependencies.
"""
from __future__ import annotations

import argparse
import asyncio
import base64
from collections import deque
import json
import os
from pathlib import Path
import sys
import threading
import time
from typing import Any

from fastapi import FastAPI, Header, HTTPException, Query, Request
from fastapi.responses import (
    FileResponse,
    HTMLResponse,
    JSONResponse,
    PlainTextResponse,
    RedirectResponse,
    Response,
    StreamingResponse,
)

HERE = Path(__file__).resolve().parent
STATIC_DIR = HERE / "static"
CONFIG_PATH = HERE / "config.local.json"
DEFAULT_DATA_DIR = HERE / "data"

sys.path.insert(0, str(HERE))
from store import StreetStore  # noqa: E402
from telegram_client import TelegramNotifier  # noqa: E402

DEFAULT_CONFIG: dict[str, Any] = {
    "robot_id": "robot-1",
    "auth_token": "",
    "tg_bot_token": "",
    "tg_chat_id": "",
    "supabase_url": "",
    "supabase_key": "",
    "max_gps_accuracy_m": 12.0,
    "litter_pause_s": 1.2,
    "litter_min_conf": 0.35,
    "obstacle_wait_s": 4.0,
    "max_linear_mps": 0.30,
    "max_angular_rads": 1.10,
}

ESP32_STALE_S = 0.60
BRIDGE_ONLINE_TTL_S = 2.5
MAX_FRAME_BYTES = 200_000
MAX_LITTER_PHOTO_BYTES = 2_500_000


class EventBroker:
    """In-memory async SSE pub/sub broker per (robot_id, role)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._subs: dict[tuple[str, str], set[asyncio.Queue]] = {}
        self._loop: asyncio.AbstractEventLoop | None = None

    def set_loop(self, loop: asyncio.AbstractEventLoop) -> None:
        self._loop = loop

    def subscribe(self, robot_id: str, role: str) -> asyncio.Queue:
        q: asyncio.Queue = asyncio.Queue(maxsize=64)
        key = (robot_id, role)
        with self._lock:
            self._subs.setdefault(key, set()).add(q)
        return q

    def unsubscribe(self, robot_id: str, role: str, q: asyncio.Queue) -> None:
        key = (robot_id, role)
        with self._lock:
            bucket = self._subs.get(key)
            if bucket:
                bucket.discard(q)
                if not bucket:
                    self._subs.pop(key, None)

    def publish(self, robot_id: str, role: str, event_name: str, data: dict[str, Any]) -> None:
        msg = (event_name, json.dumps(data, ensure_ascii=False))
        with self._lock:
            targets = list(self._subs.get((robot_id, role), ()))
        if not targets:
            return

        def _deliver(q: asyncio.Queue) -> None:
            if q.full():
                try:
                    q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            try:
                q.put_nowait(msg)
            except asyncio.QueueFull:
                pass

        for q in targets:
            if self._loop and self._loop.is_running():
                try:
                    running = asyncio.get_running_loop()
                except RuntimeError:
                    running = None
                if running is self._loop:
                    _deliver(q)
                else:
                    self._loop.call_soon_threadsafe(_deliver, q)
            else:
                _deliver(q)

    def online_counts(self, robot_id: str) -> dict[str, int]:
        with self._lock:
            return {
                "robot": len(self._subs.get((robot_id, "robot"), ())),
                "operator": len(self._subs.get((robot_id, "operator"), ())),
            }


def _load_config(path: Path) -> dict[str, Any]:
    cfg = dict(DEFAULT_CONFIG)
    if path.is_file():
        try:
            loaded = json.loads(path.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                cfg.update({k: v for k, v in loaded.items() if k in DEFAULT_CONFIG})
        except Exception:
            pass
    else:
        try:
            path.write_text(json.dumps(cfg, indent=2, ensure_ascii=False), encoding="utf-8")
        except Exception:
            pass

    if os.environ.get("STREET_AUTH_TOKEN"):
        cfg["auth_token"] = os.environ["STREET_AUTH_TOKEN"].strip()
    if os.environ.get("TG_BOT_TOKEN"):
        cfg["tg_bot_token"] = os.environ["TG_BOT_TOKEN"].strip()
    if os.environ.get("TG_CHAT_ID"):
        cfg["tg_chat_id"] = os.environ["TG_CHAT_ID"].strip()
    if os.environ.get("SUPABASE_URL"):
        cfg["supabase_url"] = os.environ["SUPABASE_URL"].strip()
    if os.environ.get("SUPABASE_KEY"):
        cfg["supabase_key"] = os.environ["SUPABASE_KEY"].strip()
    return cfg


def mirror_to_supabase(supabase_url: str, supabase_key: str, record: dict[str, Any]) -> tuple[bool, str]:
    """Best-effort pure-stdlib mirror of a litter report row to Supabase REST API."""
    base = (supabase_url or "").strip().rstrip("/")
    key = (supabase_key or "").strip()
    if not base or not key:
        return False, "Supabase sozlanmagan"

    import urllib.error
    import urllib.request

    url = f"{base}/rest/v1/litter_reports"
    row = {
        "id": record.get("id"),
        "robot_id": record.get("robot_id") or "robot-1",
        "created_at": float(record.get("created_at") or time.time()),
        "lat": float(record.get("lat") or 0.0),
        "lon": float(record.get("lon") or 0.0),
        "accuracy_m": record.get("accuracy_m"),
        "heading_deg": record.get("heading_deg"),
        "label": record.get("label") or "chiqindi",
        "confidence": record.get("confidence"),
        "source": record.get("source") or "ai",
        "maps_url": record.get("maps_url") or "",
        "cleaned": bool(record.get("cleaned", False)),
    }
    req = urllib.request.Request(
        url,
        data=json.dumps(row).encode("utf-8"),
        headers={
            "Content-Type": "application/json",
            "apikey": key,
            "Authorization": f"Bearer {key}",
            "Prefer": "resolution=merge-duplicates,return=minimal",
        },
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=10.0):
            return True, "OK"
    except urllib.error.HTTPError as exc:
        return False, f"HTTP {exc.code}"
    except Exception as exc:
        return False, str(exc)[:180]


def _save_config(path: Path, cfg: dict[str, Any]) -> None:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(cfg, indent=2, ensure_ascii=False), encoding="utf-8")
    os.replace(tmp, path)


def _decode_b64_image(raw_b64: str, max_bytes: int) -> bytes:
    if not raw_b64:
        return b""
    s = raw_b64.strip()
    if s.startswith("data:") and "," in s:
        s = s.split(",", 1)[1]
    data = base64.b64decode(s, validate=False)
    if len(data) > max_bytes:
        raise ValueError(f"Rasm hajmi juda katta ({len(data)} > {max_bytes} bayt)")
    return data


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def create_app(
    data_dir: str | Path | None = None,
    config_path: str | Path | None = None,
    notifier: TelegramNotifier | None = None,
    sync_telegram: bool = False,
) -> FastAPI:
    app = FastAPI(title="Street Robot Relay Server", version="1.0.0")
    cfg_file = Path(config_path) if config_path else CONFIG_PATH
    store = StreetStore(str(data_dir or DEFAULT_DATA_DIR))
    broker = EventBroker()
    tg = notifier or TelegramNotifier()
    cfg_lock = threading.Lock()
    state_lock = threading.Lock()
    config = _load_config(cfg_file)

    latest_telemetry: dict[str, dict[str, Any]] = {}
    latest_frames: dict[str, tuple[bytes, float]] = {}
    frame_seqs: dict[str, int] = {}
    frame_waiters: dict[str, set[asyncio.Event]] = {}
    esp_cmds: dict[str, dict[str, Any]] = {}
    esp_aux_queues: dict[str, deque[str]] = {}
    bridge_last_poll: dict[str, float] = {}
    bridge_online_state: dict[str, bool] = {}

    def _bridge_status(robot_id: str) -> dict[str, Any]:
        with state_lock:
            last = bridge_last_poll.get(robot_id)
            age_s = round(max(0.0, time.monotonic() - last), 3) if last is not None else None
            online = (age_s is not None and age_s <= BRIDGE_ONLINE_TTL_S)
            prev = bridge_online_state.get(robot_id)
            bridge_online_state[robot_id] = online
        payload = {"robot_id": robot_id, "online": online, "age_s": age_s}
        if prev is not None and prev != online:
            broker.publish(robot_id, "robot", "bridge_status", payload)
            broker.publish(robot_id, "operator", "bridge_status", payload)
        return payload

    def _notify_frame(robot_id: str, jpg: bytes) -> None:
        now = time.time()
        with state_lock:
            latest_frames[robot_id] = (jpg, now)
            frame_seqs[robot_id] = frame_seqs.get(robot_id, 0) + 1
            waiters = list(frame_waiters.get(robot_id, ()))
        for ev in waiters:
            ev.set()

    app.state.store = store
    app.state.config = config
    app.state.broker = broker
    app.state.notifier = tg

    @app.on_event("startup")
    async def _on_startup() -> None:
        broker.set_loop(asyncio.get_running_loop())

    def _get_robot_id(robot_id: str | None) -> str:
        with cfg_lock:
            default_id = str(config.get("robot_id") or "robot-1")
        rid = (robot_id or default_id).strip()
        return rid[:48] or default_id

    def _check_auth(x_auth_token: str | None, query_token: str | None) -> None:
        with cfg_lock:
            expected = str(config.get("auth_token") or "").strip()
        if not expected:
            return
        provided = (x_auth_token or query_token or "").strip()
        if provided != expected:
            raise HTTPException(status_code=401, detail="Avtorizatsiya xatosi (noto'g'ri token)")

    def _masked_config() -> dict[str, Any]:
        with cfg_lock:
            return {
                "robot_id": config.get("robot_id", "robot-1"),
                "has_tg_token": bool(str(config.get("tg_bot_token") or "").strip()),
                "tg_chat_id": str(config.get("tg_chat_id") or ""),
                "supabase_url": str(config.get("supabase_url") or ""),
                "has_supabase": bool(
                    str(config.get("supabase_url") or "").strip()
                    and str(config.get("supabase_key") or "").strip()
                ),
                "auth_required": bool(str(config.get("auth_token") or "").strip()),
                "max_gps_accuracy_m": float(config.get("max_gps_accuracy_m", 12.0)),
                "litter_pause_s": float(config.get("litter_pause_s", 1.2)),
                "litter_min_conf": float(config.get("litter_min_conf", 0.35)),
                "obstacle_wait_s": float(config.get("obstacle_wait_s", 4.0)),
                "max_linear_mps": float(config.get("max_linear_mps", 0.30)),
                "max_angular_rads": float(config.get("max_angular_rads", 1.10)),
            }

    def _set_esp_cmd(robot_id: str, vx: float, vy: float, wz: float, stop: bool = False) -> None:
        with state_lock:
            esp_cmds[robot_id] = {
                "vx": 0.0 if stop else _clamp(float(vx), -0.40, 0.40),
                "vy": 0.0 if stop else _clamp(float(vy), -0.40, 0.40),
                "wz": 0.0 if stop else _clamp(float(wz), -1.50, 1.50),
                "stop": bool(stop),
                "ts": time.monotonic(),
            }

    def _queue_esp_aux(robot_id: str, ch: int, val: int) -> None:
        ch_i = int(_clamp(float(ch), 1, 4))
        val_i = int(_clamp(float(val), 0, 255))
        with state_lock:
            q = esp_aux_queues.setdefault(robot_id, deque(maxlen=16))
            q.append(f"AUX,{ch_i},{val_i}")

    def _dispatch_telegram_report(report_id: str, jpeg_bytes: bytes, meta: dict[str, Any]) -> None:
        with cfg_lock:
            bot_token = str(config.get("tg_bot_token") or "").strip()
            chat_id = str(config.get("tg_chat_id") or "").strip()
        if not bot_token or not chat_id:
            store.update_tg_status(report_id, False, "Telegram sozlanmagan")
            updated = store.get_litter_report(report_id)
            if updated:
                broker.publish(meta.get("robot_id", "robot-1"), "operator", "litter_update", updated)
            return

        ok, detail, _msg_id = tg.send_litter_report(bot_token, chat_id, jpeg_bytes, meta)
        store.update_tg_status(report_id, ok, "" if ok else detail)
        updated = store.get_litter_report(report_id)
        if updated:
            broker.publish(meta.get("robot_id", "robot-1"), "operator", "litter_update", updated)

    # ------------------------------------------------------------------ Pages
    @app.get("/")
    async def root_redirect():
        return RedirectResponse(url="/operator", status_code=302)

    @app.get("/robot")
    async def robot_page():
        path = STATIC_DIR / "robot.html"
        if not path.is_file():
            return HTMLResponse("<h1>robot.html topilmadi</h1>", status_code=404)
        return FileResponse(path, headers={"Cache-Control": "no-cache"})

    @app.get("/operator")
    async def operator_page():
        path = STATIC_DIR / "operator.html"
        if not path.is_file():
            return HTMLResponse("<h1>operator.html topilmadi</h1>", status_code=404)
        return FileResponse(path, headers={"Cache-Control": "no-cache"})

    @app.get("/manifest.json")
    async def manifest():
        return FileResponse(
            STATIC_DIR / "manifest.json",
            media_type="application/manifest+json",
            headers={"Cache-Control": "no-cache"},
        )

    @app.get("/sw.js")
    async def service_worker():
        return FileResponse(
            STATIC_DIR / "sw.js",
            media_type="application/javascript",
            headers={"Service-Worker-Allowed": "/", "Cache-Control": "no-cache"},
        )

    @app.get("/static/{rel_path:path}")
    async def static_asset(rel_path: str):
        base = STATIC_DIR.resolve()
        candidate = (base / rel_path).resolve()
        try:
            candidate.relative_to(base)
        except ValueError:
            raise HTTPException(status_code=403, detail="Ruxsat yo'q")
        if not candidate.is_file():
            raise HTTPException(status_code=404, detail="Fayl topilmadi")
        media = None
        if candidate.suffix == ".js":
            media = "application/javascript"
        elif candidate.suffix == ".css":
            media = "text/css"
        elif candidate.suffix == ".json":
            media = "application/json"
        return FileResponse(candidate, media_type=media, headers={"Cache-Control": "no-cache"})

    @app.get("/api/health")
    async def health(robot_id: str | None = Query(default=None)):
        rid = _get_robot_id(robot_id)
        return {
            "ok": True,
            "robot_id": rid,
            "online": broker.online_counts(rid),
            "bridge": _bridge_status(rid),
            "ts": time.time(),
        }

    # ------------------------------------------------------------------ Config
    @app.get("/api/config")
    async def get_config(
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        return _masked_config()

    @app.post("/api/config")
    async def update_config(
        request: Request,
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        body = await request.json()
        if not isinstance(body, dict):
            raise HTTPException(status_code=400, detail="Noto'g'ri JSON")
        with cfg_lock:
            if "robot_id" in body and str(body["robot_id"]).strip():
                config["robot_id"] = str(body["robot_id"]).strip()[:48]
            if "tg_bot_token" in body and str(body["tg_bot_token"]).strip():
                config["tg_bot_token"] = str(body["tg_bot_token"]).strip()
            if "clear_tg_token" in body and body["clear_tg_token"]:
                config["tg_bot_token"] = ""
            if "tg_chat_id" in body:
                config["tg_chat_id"] = str(body["tg_chat_id"]).strip()
            if "supabase_url" in body:
                config["supabase_url"] = str(body["supabase_url"]).strip().rstrip("/")
            if "supabase_key" in body and str(body["supabase_key"]).strip():
                config["supabase_key"] = str(body["supabase_key"]).strip()
            if "auth_token" in body:
                config["auth_token"] = str(body["auth_token"]).strip()
            for num_key, lo, hi in [
                ("max_gps_accuracy_m", 3.0, 50.0),
                ("litter_pause_s", 0.3, 5.0),
                ("litter_min_conf", 0.15, 0.95),
                ("obstacle_wait_s", 1.0, 15.0),
                ("max_linear_mps", 0.08, 0.40),
                ("max_angular_rads", 0.30, 1.50),
            ]:
                if num_key in body:
                    try:
                        config[num_key] = round(_clamp(float(body[num_key]), lo, hi), 2)
                    except (TypeError, ValueError):
                        pass
            _save_config(cfg_file, config)
            rid = str(config["robot_id"])

        masked = _masked_config()
        broker.publish(rid, "robot", "config", masked)
        broker.publish(rid, "operator", "config", masked)
        return {"ok": True, "config": masked}

    @app.post("/api/telegram/test")
    async def telegram_test(
        request: Request,
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        try:
            body = await request.json()
        except Exception:
            body = {}
        with cfg_lock:
            bot_token = str(body.get("tg_bot_token") or config.get("tg_bot_token") or "").strip()
            chat_id = str(body.get("tg_chat_id") or config.get("tg_chat_id") or "").strip()
            rid = str(config.get("robot_id") or "robot-1")
        text = (
            f"Street Robot ({rid}) Telegram aloqa testi muvaffaqiyatli!\n"
            f"Vaqt: {time.strftime('%Y-%m-%d %H:%M:%S')}"
        )
        ok, detail, msg_id = await asyncio.to_thread(tg.send_test_message, bot_token, chat_id, text)
        if not ok:
            return JSONResponse({"ok": False, "error": detail}, status_code=400)
        return {"ok": True, "message_id": msg_id, "detail": detail}

    # ------------------------------------------------------------------ SSE
    @app.get("/api/events/{role}")
    async def sse_events(
        role: str,
        request: Request,
        robot_id: str | None = Query(default=None),
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        if role not in ("robot", "operator"):
            raise HTTPException(status_code=400, detail="Noto'g'ri role")
        _check_auth(x_auth_token, token)
        rid = _get_robot_id(robot_id)
        broker.set_loop(asyncio.get_running_loop())
        q = broker.subscribe(rid, role)

        async def _gen():
            try:
                # Send initial snapshot so newly opened tabs are immediately synced
                init_route = store.get_route(rid)
                init_payload = {
                    "robot_id": rid,
                    "role": role,
                    "online": broker.online_counts(rid),
                    "bridge": _bridge_status(rid),
                    "config": _masked_config(),
                    "route": init_route,
                    "telemetry": latest_telemetry.get(rid),
                    "ts": time.time(),
                }
                yield f"event: hello\ndata: {json.dumps(init_payload, ensure_ascii=False)}\n\n"
                broker.publish(rid, "operator", "presence", broker.online_counts(rid))
                while True:
                    if await request.is_disconnected():
                        break
                    try:
                        event_name, payload_str = await asyncio.wait_for(q.get(), timeout=15.0)
                        yield f"event: {event_name}\ndata: {payload_str}\n\n"
                    except asyncio.TimeoutError:
                        yield ": keepalive\n\n"
            finally:
                broker.unsubscribe(rid, role, q)
                broker.publish(rid, "operator", "presence", broker.online_counts(rid))

        return StreamingResponse(
            _gen(),
            media_type="text/event-stream",
            headers={
                "Cache-Control": "no-cache",
                "Connection": "keep-alive",
                "X-Accel-Buffering": "no",
            },
        )

    # ------------------------------------------------------------------ Operator
    @app.get("/api/route")
    async def get_route(
        robot_id: str | None = Query(default=None),
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        rid = _get_robot_id(robot_id)
        return {"ok": True, "route": store.get_route(rid)}

    @app.post("/api/operator/route")
    async def set_route(
        request: Request,
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        body = await request.json()
        rid = _get_robot_id(body.get("robot_id"))
        raw_wps = body.get("waypoints") or []
        if not isinstance(raw_wps, list) or len(raw_wps) < 2:
            raise HTTPException(status_code=400, detail="Kamida 2 ta nuqta (A va B) kerak")

        waypoints = []
        for idx, wp in enumerate(raw_wps[:100]):
            waypoints.append(
                {
                    "lat": float(wp["lat"]),
                    "lon": float(wp["lon"]),
                    "name": str(wp.get("name") or f"WP{idx + 1}")[:40],
                }
            )
        saved = store.save_route(
            rid,
            {
                "waypoints": waypoints,
                "mode": str(body.get("mode") or "A_TO_B"),
            },
        )
        broker.publish(rid, "robot", "route", saved)
        broker.publish(rid, "operator", "route", saved)
        return {"ok": True, "route": saved}

    @app.post("/api/operator/cmd")
    async def operator_cmd(
        request: Request,
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        body = await request.json()
        rid = _get_robot_id(body.get("robot_id"))
        cmd = str(body.get("cmd") or "").strip().upper()
        if not cmd:
            raise HTTPException(status_code=400, detail="Buyruq bo'sh")

        payload = {
            **body,
            "cmd": cmd,
            "robot_id": rid,
            "ts": time.time(),
        }
        if cmd == "STOP":
            _set_esp_cmd(rid, 0.0, 0.0, 0.0, stop=True)
        elif cmd == "MANUAL":
            _set_esp_cmd(
                rid,
                float(body.get("vx") or 0.0),
                float(body.get("vy") or 0.0),
                float(body.get("wz") or 0.0),
                stop=False,
            )
        elif cmd == "AUX":
            _queue_esp_aux(rid, int(body.get("ch") or 1), int(body.get("val") or 0))

        broker.publish(rid, "robot", "cmd", payload)
        return {"ok": True, "cmd": cmd}

    # ------------------------------------------------------------------ Robot
    @app.post("/api/robot/drive")
    async def robot_drive(
        request: Request,
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        body = await request.json()
        rid = _get_robot_id(body.get("robot_id"))
        stop = bool(body.get("stop", False))
        _set_esp_cmd(
            rid,
            float(body.get("vx") or 0.0),
            float(body.get("vy") or 0.0),
            float(body.get("wz") or 0.0),
            stop=stop,
        )
        b = _bridge_status(rid)
        return {"ok": True, "bridge_ok": b["online"], "bridge_age_s": b["age_s"]}

    @app.post("/api/robot/telemetry")
    async def robot_telemetry(
        request: Request,
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        body = await request.json()
        rid = _get_robot_id(body.get("robot_id"))
        b = _bridge_status(rid)
        tel = {
            **body,
            "robot_id": rid,
            "bridge_ok": b["online"],
            "server_ts": time.time(),
        }
        with state_lock:
            latest_telemetry[rid] = tel

        state = str(body.get("state") or "IDLE").upper()
        if state in ("STOP", "SAFETY_STOP", "IDLE", "PAUSED", "ARRIVED", "LITTER_PAUSE", "OBSTACLE_WAIT"):
            _set_esp_cmd(rid, 0.0, 0.0, 0.0, stop=True)
        else:
            _set_esp_cmd(
                rid,
                float(body.get("vx") or 0.0),
                float(body.get("vy") or 0.0),
                float(body.get("wz") or 0.0),
                stop=False,
            )

        broker.publish(rid, "operator", "telemetry", tel)
        return {"ok": True, "bridge_ok": b["online"], "bridge_age_s": b["age_s"]}

    @app.post("/api/robot/frame")
    async def upload_frame(
        request: Request,
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        body = await request.json()
        rid = _get_robot_id(body.get("robot_id"))
        raw_b64 = str(body.get("image_b64") or "")
        try:
            jpg = _decode_b64_image(raw_b64, MAX_FRAME_BYTES)
        except ValueError as exc:
            raise HTTPException(status_code=413, detail=str(exc))
        if not jpg:
            raise HTTPException(status_code=400, detail="Rasm bo'sh")
        _notify_frame(rid, jpg)
        return {"ok": True, "size": len(jpg)}

    @app.post("/api/robot/frame_bin")
    async def upload_frame_bin(
        request: Request,
        robot_id: str | None = Query(default=None),
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        rid = _get_robot_id(robot_id)
        jpg = await request.body()
        if not jpg:
            raise HTTPException(status_code=400, detail="Rasm bo'sh")
        if len(jpg) > MAX_FRAME_BYTES:
            raise HTTPException(status_code=413, detail=f"Rasm hajmi juda katta ({len(jpg)} > {MAX_FRAME_BYTES} bayt)")
        _notify_frame(rid, jpg)
        return {"ok": True, "size": len(jpg)}

    @app.get("/api/robot/mjpeg")
    async def mjpeg_stream(
        request: Request,
        robot_id: str | None = Query(default=None),
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        rid = _get_robot_id(robot_id)

        async def _gen():
            ev = asyncio.Event()
            with state_lock:
                frame_waiters.setdefault(rid, set()).add(ev)
                last_seq = -1
            try:
                while True:
                    if await request.is_disconnected():
                        break
                    with state_lock:
                        cur_seq = frame_seqs.get(rid, 0)
                        item = latest_frames.get(rid)
                    if item and cur_seq != last_seq:
                        last_seq = cur_seq
                        jpg = item[0]
                        yield (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                            + jpg
                            + b"\r\n"
                        )
                    ev.clear()
                    try:
                        await asyncio.wait_for(ev.wait(), timeout=15.0)
                    except asyncio.TimeoutError:
                        continue
            finally:
                with state_lock:
                    bucket = frame_waiters.get(rid)
                    if bucket:
                        bucket.discard(ev)
                        if not bucket:
                            frame_waiters.pop(rid, None)

        return StreamingResponse(
            _gen(),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers={
                "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
                "Pragma": "no-cache",
                "X-Accel-Buffering": "no",
            },
        )

    @app.get("/api/robot/latest_frame.jpg")
    async def get_latest_frame(
        robot_id: str | None = Query(default=None),
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        rid = _get_robot_id(robot_id)
        with state_lock:
            item = latest_frames.get(rid)
        if not item:
            return Response(status_code=204)
        return Response(
            content=item[0],
            media_type="image/jpeg",
            headers={"Cache-Control": "no-store"},
        )

    @app.post("/api/webrtc/signal")
    async def webrtc_signal(
        request: Request,
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        body = await request.json()
        rid = _get_robot_id(body.get("robot_id"))
        target = str(body.get("target") or "").strip().lower()
        if target not in ("robot", "operator"):
            raise HTTPException(status_code=400, detail="target robot yoki operator bo'lishi kerak")
        broker.publish(rid, target, "webrtc_signal", body)
        return {"ok": True}

    # ------------------------------------------------------------------ Litter DB + Telegram
    @app.post("/api/litter/report")
    async def create_litter_report(
        request: Request,
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        body = await request.json()
        rid = _get_robot_id(body.get("robot_id"))
        report_id = str(body.get("id") or f"lit_{int(time.time() * 1000)}").strip()
        if "lat" not in body or "lon" not in body:
            raise HTTPException(status_code=400, detail="lat va lon majburiy")

        raw_b64 = str(body.get("image_b64") or "")
        try:
            jpeg_bytes = _decode_b64_image(raw_b64, MAX_LITTER_PHOTO_BYTES) if raw_b64 else b""
        except ValueError as exc:
            raise HTTPException(status_code=413, detail=str(exc))

        meta = {
            "id": report_id,
            "robot_id": rid,
            "created_at": float(body.get("timestamp") or time.time() * 1000.0) / (
                1000.0 if float(body.get("timestamp") or 0) > 1e12 else 1.0
            )
            if body.get("timestamp")
            else time.time(),
            "lat": float(body["lat"]),
            "lon": float(body["lon"]),
            "accuracy_m": float(body["accuracy_m"]) if body.get("accuracy_m") is not None else None,
            "heading_deg": float(body["heading_deg"]) if body.get("heading_deg") is not None else None,
            "label": str(body.get("label") or "chiqindi")[:64],
            "confidence": float(body["confidence"]) if body.get("confidence") is not None else None,
            "source": str(body.get("source") or "ai")[:32],
            "sim_mode": bool(body.get("sim_mode", False)),
        }

        record, is_new = store.save_litter_report(meta, jpeg_bytes)
        if not is_new:
            return {"ok": True, "duplicate": True, "report": record}

        broker.publish(rid, "operator", "litter_event", record)

        with cfg_lock:
            sb_url = str(config.get("supabase_url") or "").strip()
            sb_key = str(config.get("supabase_key") or "").strip()
        if sb_url and sb_key:
            if sync_telegram:
                mirror_to_supabase(sb_url, sb_key, record)
            else:
                threading.Thread(
                    target=mirror_to_supabase,
                    args=(sb_url, sb_key, dict(record)),
                    daemon=True,
                ).start()

        if jpeg_bytes:
            if sync_telegram:
                _dispatch_telegram_report(report_id, jpeg_bytes, meta)
                record = store.get_litter_report(report_id) or record
            else:
                threading.Thread(
                    target=_dispatch_telegram_report,
                    args=(report_id, jpeg_bytes, meta),
                    daemon=True,
                ).start()

        return {"ok": True, "duplicate": False, "report": record}

    @app.get("/api/litter")
    async def list_litter(
        limit: int = Query(default=200),
        robot_id: str | None = Query(default=None),
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        return {"ok": True, "items": store.list_litter_reports(limit=limit, robot_id=robot_id)}

    @app.get("/api/litter/photo/{report_id}")
    async def get_litter_photo(report_id: str):
        path = store.get_photo_abspath(report_id)
        if not path:
            raise HTTPException(status_code=404, detail="Rasm topilmadi")
        return FileResponse(path, media_type="image/jpeg")

    @app.post("/api/litter/{report_id}/cleaned")
    async def toggle_litter_cleaned(
        report_id: str,
        request: Request,
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        body = await request.json()
        cleaned = bool(body.get("cleaned", True))
        updated = store.mark_cleaned(report_id, cleaned)
        if not updated:
            raise HTTPException(status_code=404, detail="Topilmadi")
        broker.publish(updated["robot_id"], "operator", "litter_update", updated)
        return {"ok": True, "report": updated}

    @app.get("/api/litter/export.geojson")
    async def export_geojson(
        robot_id: str | None = Query(default=None),
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        data = store.export_geojson(robot_id=robot_id)
        return JSONResponse(
            content=data,
            headers={"Content-Disposition": 'attachment; filename="litter_reports.geojson"'},
        )

    # ------------------------------------------------------------------ Single-Board UNO+WiFi (ESP8266) Bridge
    @app.get("/api/bridge/poll")
    @app.get("/api/esp32/poll")
    async def bridge_poll(
        robot_id: str | None = Query(default=None),
        x_auth_token: str | None = Header(default=None),
        token: str | None = Query(default=None),
    ):
        _check_auth(x_auth_token, token)
        rid = _get_robot_id(robot_id)
        now = time.monotonic()
        with state_lock:
            bridge_last_poll[rid] = now
            prev_online = bridge_online_state.get(rid, False)
            bridge_online_state[rid] = True
            aux_q = esp_aux_queues.get(rid)
            if aux_q:
                resp_line = aux_q.popleft() + "\n"
            else:
                cmd = esp_cmds.get(rid)
                if not cmd or (now - cmd["ts"]) > ESP32_STALE_S or cmd.get("stop"):
                    resp_line = "STOP\n"
                else:
                    resp_line = f"V,{cmd['vx']:.3f},{cmd['vy']:.3f},{cmd['wz']:.3f}\n"
        if not prev_online:
            payload = {"robot_id": rid, "online": True, "age_s": 0.0}
            broker.publish(rid, "robot", "bridge_status", payload)
            broker.publish(rid, "operator", "bridge_status", payload)
        return PlainTextResponse(resp_line)

    return app


app = create_app()


def main() -> None:
    parser = argparse.ArgumentParser(description="Street Autonomous Robot Relay Server")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=int(os.environ.get("PORT", "8095")))
    args = parser.parse_args()
    import uvicorn

    uvicorn.run(app, host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()
