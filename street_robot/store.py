# -*- coding: utf-8 -*-
"""SQLite + local photo store for street_robot."""
import json
import os
import sqlite3
import threading
import time
from typing import Any


class StreetStore:
    """Thread-safe SQLite store for litter reports and saved routes."""

    def __init__(self, data_dir: str):
        self.data_dir = os.path.abspath(data_dir)
        self.photos_dir = os.path.join(self.data_dir, "photos")
        os.makedirs(self.photos_dir, exist_ok=True)
        self.db_path = os.path.join(self.data_dir, "street_robot.db")
        self._lock = threading.Lock()
        self._init_db()

    def _connect(self) -> sqlite3.Connection:
        conn = sqlite3.connect(self.db_path, timeout=10.0)
        conn.row_factory = sqlite3.Row
        return conn

    def _init_db(self) -> None:
        with self._lock:
            conn = self._connect()
            try:
                conn.execute(
                    """
                    CREATE TABLE IF NOT EXISTS litter_reports (
                        id TEXT PRIMARY KEY,
                        robot_id TEXT NOT NULL,
                        created_at REAL NOT NULL,
                        lat REAL NOT NULL,
                        lon REAL NOT NULL,
                        accuracy_m REAL,
                        heading_deg REAL,
                        label TEXT,
                        confidence REAL,
                        source TEXT,
                        photo_path TEXT,
                        tg_sent INTEGER DEFAULT 0,
                        tg_error TEXT,
                        cleaned INTEGER DEFAULT 0
                    )
                    """
                )
                conn.execute(
                    """
                    CREATE TABLE IF NOT EXISTS routes (
                        robot_id TEXT PRIMARY KEY,
                        updated_at REAL NOT NULL,
                        payload_json TEXT NOT NULL
                    )
                    """
                )
                conn.commit()
            finally:
                conn.close()

    @staticmethod
    def _safe_filename(report_id: str) -> str:
        cleaned = "".join(ch for ch in str(report_id) if ch.isalnum() or ch in ("-", "_"))
        if not cleaned:
            cleaned = f"r_{int(time.time() * 1000)}"
        return f"{cleaned[:96]}.jpg"

    def get_litter_report(self, report_id: str) -> dict[str, Any] | None:
        with self._lock:
            conn = self._connect()
            try:
                row = conn.execute(
                    "SELECT * FROM litter_reports WHERE id = ?", (report_id,)
                ).fetchone()
                return self._row_to_dict(row) if row else None
            finally:
                conn.close()

    def save_litter_report(self, report: dict[str, Any], jpeg_bytes: bytes | None) -> tuple[dict[str, Any], bool]:
        """Idempotent save. Returns (record_dict, is_new)."""
        report_id = str(report["id"]).strip()
        existing = self.get_litter_report(report_id)
        if existing is not None:
            return existing, False

        photo_filename = ""
        if jpeg_bytes:
            photo_filename = self._safe_filename(report_id)
            photo_full = os.path.join(self.photos_dir, photo_filename)
            with open(photo_full, "wb") as f:
                f.write(jpeg_bytes)

        created_at = float(report.get("created_at") or time.time())
        record = {
            "id": report_id,
            "robot_id": str(report.get("robot_id") or "robot-1"),
            "created_at": created_at,
            "lat": float(report.get("lat", 0.0)),
            "lon": float(report.get("lon", 0.0)),
            "accuracy_m": float(report["accuracy_m"]) if report.get("accuracy_m") is not None else None,
            "heading_deg": float(report["heading_deg"]) if report.get("heading_deg") is not None else None,
            "label": str(report.get("label") or "chiqindi"),
            "confidence": float(report["confidence"]) if report.get("confidence") is not None else None,
            "source": str(report.get("source") or "ai"),
            "photo_path": photo_filename,
            "tg_sent": int(report.get("tg_sent") or 0),
            "tg_error": report.get("tg_error") or "",
            "cleaned": int(report.get("cleaned") or 0),
        }

        with self._lock:
            conn = self._connect()
            try:
                conn.execute(
                    """
                    INSERT OR IGNORE INTO litter_reports (
                        id, robot_id, created_at, lat, lon, accuracy_m, heading_deg,
                        label, confidence, source, photo_path, tg_sent, tg_error, cleaned
                    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                    """,
                    (
                        record["id"],
                        record["robot_id"],
                        record["created_at"],
                        record["lat"],
                        record["lon"],
                        record["accuracy_m"],
                        record["heading_deg"],
                        record["label"],
                        record["confidence"],
                        record["source"],
                        record["photo_path"],
                        record["tg_sent"],
                        record["tg_error"],
                        record["cleaned"],
                    ),
                )
                inserted = conn.total_changes > 0
                conn.commit()
            finally:
                conn.close()

        saved = self.get_litter_report(report_id) or self._row_to_dict(record)
        if inserted:
            self.prune_old_reports(max_keep=200)
        return saved, inserted

    def prune_old_reports(self, max_keep: int = 200) -> int:
        """Removes oldest litter rows and photo files beyond max_keep to keep disk lean."""
        max_keep = max(1, int(max_keep))
        removed_paths: list[str] = []
        with self._lock:
            conn = self._connect()
            try:
                rows = conn.execute(
                    "SELECT id, photo_path FROM litter_reports ORDER BY created_at DESC LIMIT -1 OFFSET ?",
                    (max_keep,),
                ).fetchall()
                if not rows:
                    return 0
                ids = [r["id"] for r in rows]
                removed_paths = [r["photo_path"] for r in rows if r["photo_path"]]
                placeholders = ",".join("?" for _ in ids)
                conn.execute(f"DELETE FROM litter_reports WHERE id IN ({placeholders})", ids)
                conn.commit()
            finally:
                conn.close()

        for fname in removed_paths:
            candidate = os.path.abspath(os.path.join(self.photos_dir, os.path.basename(fname)))
            if os.path.commonpath([self.photos_dir, candidate]) == self.photos_dir and os.path.isfile(candidate):
                try:
                    os.remove(candidate)
                except OSError:
                    pass
        return len(removed_paths)

    def update_tg_status(self, report_id: str, sent: bool, error: str = "") -> None:
        with self._lock:
            conn = self._connect()
            try:
                conn.execute(
                    "UPDATE litter_reports SET tg_sent = ?, tg_error = ? WHERE id = ?",
                    (1 if sent else 0, (error or "")[:300], report_id),
                )
                conn.commit()
            finally:
                conn.close()

    def mark_cleaned(self, report_id: str, cleaned: bool) -> dict[str, Any] | None:
        with self._lock:
            conn = self._connect()
            try:
                conn.execute(
                    "UPDATE litter_reports SET cleaned = ? WHERE id = ?",
                    (1 if cleaned else 0, report_id),
                )
                conn.commit()
                row = conn.execute(
                    "SELECT * FROM litter_reports WHERE id = ?", (report_id,)
                ).fetchone()
                return self._row_to_dict(row) if row else None
            finally:
                conn.close()

    def list_litter_reports(self, limit: int = 200, robot_id: str | None = None) -> list[dict[str, Any]]:
        limit = max(1, min(1000, int(limit)))
        with self._lock:
            conn = self._connect()
            try:
                if robot_id:
                    rows = conn.execute(
                        "SELECT * FROM litter_reports WHERE robot_id = ? ORDER BY created_at DESC LIMIT ?",
                        (robot_id, limit),
                    ).fetchall()
                else:
                    rows = conn.execute(
                        "SELECT * FROM litter_reports ORDER BY created_at DESC LIMIT ?",
                        (limit,),
                    ).fetchall()
                return [self._row_to_dict(r) for r in rows]
            finally:
                conn.close()

    def get_photo_abspath(self, report_id: str) -> str | None:
        rec = self.get_litter_report(report_id)
        if not rec or not rec.get("photo_path"):
            return None
        candidate = os.path.abspath(os.path.join(self.photos_dir, os.path.basename(rec["photo_path"])))
        if os.path.commonpath([self.photos_dir, candidate]) != self.photos_dir:
            return None
        return candidate if os.path.isfile(candidate) else None

    def save_route(self, robot_id: str, route: dict[str, Any]) -> dict[str, Any]:
        now = time.time()
        payload = {
            "robot_id": robot_id,
            "updated_at": now,
            **route,
        }
        with self._lock:
            conn = self._connect()
            try:
                conn.execute(
                    """
                    INSERT INTO routes (robot_id, updated_at, payload_json)
                    VALUES (?, ?, ?)
                    ON CONFLICT(robot_id) DO UPDATE SET
                        updated_at = excluded.updated_at,
                        payload_json = excluded.payload_json
                    """,
                    (robot_id, now, json.dumps(payload, ensure_ascii=False)),
                )
                conn.commit()
            finally:
                conn.close()
        return payload

    def get_route(self, robot_id: str) -> dict[str, Any] | None:
        with self._lock:
            conn = self._connect()
            try:
                row = conn.execute(
                    "SELECT payload_json FROM routes WHERE robot_id = ?", (robot_id,)
                ).fetchone()
                if not row:
                    return None
                return json.loads(row["payload_json"])
            finally:
                conn.close()

    @staticmethod
    def _row_to_dict(row: Any) -> dict[str, Any]:
        d = dict(row)
        d["tg_sent"] = bool(d.get("tg_sent"))
        d["cleaned"] = bool(d.get("cleaned"))
        d["photo_url"] = f"/api/litter/photo/{d['id']}" if d.get("photo_path") else ""
        d["maps_url"] = f"https://maps.google.com/?q={float(d['lat']):.6f},{float(d['lon']):.6f}"
        return d

    def export_geojson(self, robot_id: str | None = None) -> dict[str, Any]:
        items = self.list_litter_reports(limit=1000, robot_id=robot_id)
        features = []
        for item in items:
            features.append(
                {
                    "type": "Feature",
                    "geometry": {
                        "type": "Point",
                        "coordinates": [float(item["lon"]), float(item["lat"])],
                    },
                    "properties": {
                        "id": item["id"],
                        "robot_id": item["robot_id"],
                        "label": item["label"],
                        "confidence": item["confidence"],
                        "source": item["source"],
                        "accuracy_m": item["accuracy_m"],
                        "heading_deg": item["heading_deg"],
                        "created_at": item["created_at"],
                        "tg_sent": item["tg_sent"],
                        "cleaned": item["cleaned"],
                        "photo_url": item["photo_url"],
                        "maps_url": item["maps_url"],
                    },
                }
            )
        return {"type": "FeatureCollection", "features": features}
