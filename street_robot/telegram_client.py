# -*- coding: utf-8 -*-
"""Pure-stdlib Telegram Bot notifier (sendPhoto + sendLocation + sendMessage).

Never logs or exposes bot tokens in error messages.
"""
from datetime import datetime, timezone
import json
import urllib.error
import urllib.request
import uuid


def _sanitize_error(err_text: str, bot_token: str) -> str:
    text = str(err_text or "Unknown error")
    if bot_token:
        text = text.replace(bot_token, "***")
    return text[:300]


def _build_multipart(fields: dict, files: dict) -> tuple[bytes, str]:
    boundary = f"----StreetRobotBoundary{uuid.uuid4().hex}"
    chunks: list[bytes] = []

    for name, value in fields.items():
        chunks.append(f"--{boundary}\r\n".encode("utf-8"))
        chunks.append(f'Content-Disposition: form-data; name="{name}"\r\n\r\n'.encode("utf-8"))
        chunks.append(str(value).encode("utf-8"))
        chunks.append(b"\r\n")

    for name, (filename, content_type, data) in files.items():
        chunks.append(f"--{boundary}\r\n".encode("utf-8"))
        chunks.append(
            f'Content-Disposition: form-data; name="{name}"; filename="{filename}"\r\n'.encode("utf-8")
        )
        chunks.append(f"Content-Type: {content_type}\r\n\r\n".encode("utf-8"))
        chunks.append(data)
        chunks.append(b"\r\n")

    chunks.append(f"--{boundary}--\r\n".encode("utf-8"))
    return b"".join(chunks), f"multipart/form-data; boundary={boundary}"


def _format_timestamp(ts_val) -> str:
    try:
        ts_num = float(ts_val)
        if ts_num > 1e12:  # ms -> s
            ts_num /= 1000.0
        dt = datetime.fromtimestamp(ts_num, tz=timezone.utc).astimezone()
    except Exception:
        dt = datetime.now().astimezone()
    return dt.strftime("%Y-%m-%d %H:%M:%S")


def format_litter_caption(meta: dict) -> str:
    lat = float(meta.get("lat", 0.0))
    lon = float(meta.get("lon", 0.0))
    acc = meta.get("accuracy_m")
    acc_str = f"±{float(acc):.1f} m" if acc is not None else "noma'lum"
    heading = meta.get("heading_deg")
    hdg_str = f"{float(heading):.0f}°" if heading is not None else "-"
    label = str(meta.get("label") or "chiqindi")
    conf = meta.get("confidence")
    conf_str = f"{float(conf) * 100:.0f}%" if conf is not None else "-"
    source = str(meta.get("source") or "ai")
    robot_id = str(meta.get("robot_id") or "robot-1")
    ts_str = _format_timestamp(meta.get("timestamp") or meta.get("created_at"))
    sim_tag = " [SIMULYATSIYA]" if meta.get("sim_mode") else ""
    maps_url = f"https://maps.google.com/?q={lat:.6f},{lon:.6f}"

    lines = [
        f"Chiqindi aniqlandi!{sim_tag}",
        f"Robot: {robot_id}",
        f"Turi: {label} ({conf_str}, {source})",
        f"Koordinata: {lat:.6f}, {lon:.6f} ({acc_str})",
        f"Yo'nalish: {hdg_str}",
        f"Vaqt: {ts_str}",
        f"Xarita: {maps_url}",
    ]
    return "\n".join(lines)[:1024]


class TelegramNotifier:
    """Sends litter reports and test messages via Telegram Bot API."""

    def __init__(self, timeout_s: float = 15.0, base_url: str = "https://api.telegram.org", opener=None):
        self.timeout_s = float(timeout_s)
        self.base_url = base_url.rstrip("/")
        self._opener = opener  # Optional callable(req, timeout) for unit testing

    def _post_request(self, req: urllib.request.Request, bot_token: str) -> tuple[bool, str, dict]:
        try:
            if self._opener is not None:
                raw = self._opener(req, self.timeout_s)
            else:
                with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                    raw = resp.read()
            payload = json.loads(raw.decode("utf-8", errors="replace")) if raw else {}
            if payload.get("ok"):
                return True, "OK", payload
            return False, _sanitize_error(payload.get("description") or "Telegram API error", bot_token), payload
        except urllib.error.HTTPError as exc:
            body = ""
            try:
                body = exc.read().decode("utf-8", errors="replace")
            except Exception:
                pass
            return False, _sanitize_error(f"HTTP {exc.code}: {body or exc.reason}", bot_token), {}
        except Exception as exc:
            return False, _sanitize_error(str(exc), bot_token), {}

    def send_test_message(self, bot_token: str, chat_id: str, text: str) -> tuple[bool, str, int | None]:
        bot_token = (bot_token or "").strip()
        chat_id = str(chat_id or "").strip()
        if not bot_token or not chat_id:
            return False, "Telegram Bot Token yoki Chat ID kiritilmagan", None

        url = f"{self.base_url}/bot{bot_token}/sendMessage"
        body = json.dumps({"chat_id": chat_id, "text": text}).encode("utf-8")
        req = urllib.request.Request(
            url,
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        ok, detail, payload = self._post_request(req, bot_token)
        msg_id = (payload.get("result") or {}).get("message_id") if ok else None
        return ok, detail, msg_id

    def send_litter_report(
        self,
        bot_token: str,
        chat_id: str,
        jpeg_bytes: bytes,
        meta: dict,
    ) -> tuple[bool, str, int | None]:
        bot_token = (bot_token or "").strip()
        chat_id = str(chat_id or "").strip()
        if not bot_token or not chat_id:
            return False, "Telegram Bot Token yoki Chat ID kiritilmagan", None
        if not jpeg_bytes:
            return False, "Rasm bo'sh", None

        # 1) sendPhoto (multipart/form-data)
        photo_url = f"{self.base_url}/bot{bot_token}/sendPhoto"
        caption = format_litter_caption(meta)
        mp_body, content_type = _build_multipart(
            fields={"chat_id": chat_id, "caption": caption},
            files={"photo": ("litter.jpg", "image/jpeg", jpeg_bytes)},
        )
        photo_req = urllib.request.Request(
            photo_url,
            data=mp_body,
            headers={"Content-Type": content_type},
            method="POST",
        )
        ok, detail, payload = self._post_request(photo_req, bot_token)
        if not ok:
            return False, f"sendPhoto xatosi: {detail}", None
        photo_msg_id = (payload.get("result") or {}).get("message_id")

        # 2) sendLocation pin
        loc_url = f"{self.base_url}/bot{bot_token}/sendLocation"
        loc_payload = {
            "chat_id": chat_id,
            "latitude": float(meta.get("lat", 0.0)),
            "longitude": float(meta.get("lon", 0.0)),
        }
        acc = meta.get("accuracy_m")
        if acc is not None:
            loc_payload["horizontal_accuracy"] = max(0.0, min(1500.0, float(acc)))
        loc_req = urllib.request.Request(
            loc_url,
            data=json.dumps(loc_payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        loc_ok, loc_detail, _ = self._post_request(loc_req, bot_token)
        if not loc_ok:
            return True, f"Rasm yuborildi, lekin sendLocation xatosi: {loc_detail}", photo_msg_id
        return True, "OK", photo_msg_id
