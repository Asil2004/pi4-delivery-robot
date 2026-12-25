# -*- coding: utf-8 -*-
"""Yaxshilangan avtonom boshqaruv va QR-bekat yetkazib berish holat mashinasi (FSM).

Rejimlar:
  - "off"      : o'chiq (qo'lda boshqarish)
  - "free_nav" : HP60C 3D to'siqdan aylanib o'tish (smooth PWM + anti-oscillation)
  - "delivery" : QR bekatlar bo'yicha marshrut (A -> B -> ... -> Baza)

Muhim xususiyatlar:
  - Smooth PWM ramp (MAX_STEP = 28 / tik) — og'ir shassi sakrab ketmaydi
  - Burilish yo'nalishini ushlab qolish (anti-oscillation)
  - Ko'r zonadan chiqish uchun qisqa orqaga qaytish (RECOVER_BACK)
  - "Wall-is-Station" qoidasi: bekat QR kodi yaqin bo'lganda devorga urilmay aniq to'xtash
  - 12 s tiqilib qolish himoyasi (PAUSED + ovozli ogohlantirish)
"""
import json
import os
import threading
import time

from qr_stations import normalize_qr_text

MIN_PWM = 115
MAX_PWM = 200
MAX_STEP = 28
BACK_PWM = 120


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _clamp_wheel(v, allow_soft=False):
    if v == 0:
        return 0
    if v > 0:
        lo = 85 if allow_soft else MIN_PWM
        return int(_clamp(v, lo, MAX_PWM))
    lo = -MAX_PWM
    hi = -85 if allow_soft else -MIN_PWM
    return int(_clamp(v, lo, hi))


class DeliveryNavigator:
    """Thread-safe navigator for free_nav and QR-station delivery missions."""

    def __init__(self, station_store, config_path=None):
        self.store = station_store
        self.config_path = config_path
        self.lock = threading.Lock()

        # Persistent config
        self.speed = 140
        self.approach_dist = 0.65
        self.dwell_sec = 8.0
        self.qr_size_cm = 14.0
        self.return_base = False
        self.stop_on_qr = True
        self._load_config()

        # Runtime state
        self.mode = "off"       # "off" | "free_nav" | "delivery"
        self.state = "IDLE"     # IDLE | CRUISE_SEARCH | APPROACH_QR | SEARCH_SCAN | AVOID_OBSTACLE | RECOVER_BACK | ARRIVED_WAIT | LEAVE_STATION | COMPLETED | PAUSED
        self.hint = "O'chiq"
        self.cmd = "S"
        self.best_angle = 0.0
        self.best_dist = 0.0

        self.route = []
        self.route_index = 0
        self.visited = []
        self.events = []

        self._last_l = 0
        self._last_r = 0
        self._avoid_dir = 0          # -1 left, +1 right
        self._avoid_since = 0.0
        self._recover_until = 0.0
        self._just_backed = False
        self._stuck_since = None
        self._last_qr_cx = 0.0
        self._last_qr_seen_t = 0.0
        self._search_until = 0.0
        self._wait_until = None
        self._leave_until = 0.0
        self._leave_pivot_until = 0.0
        self._leave_dir = 1
        self._prev_mode = "delivery"
        self._last_seen_other = {}   # norm -> ts to throttle duplicate log entries

    # ------------------------------------------------------------ config
    def _load_config(self):
        if not self.config_path or not os.path.exists(self.config_path):
            return
        try:
            with open(self.config_path, encoding="utf-8") as f:
                d = json.load(f)
            if "speed" in d:
                self.speed = int(_clamp(int(d["speed"]), MIN_PWM, MAX_PWM))
            if "approach_dist" in d:
                self.approach_dist = round(float(_clamp(float(d["approach_dist"]), 0.40, 1.50)), 2)
            if "dwell_sec" in d:
                self.dwell_sec = round(float(_clamp(float(d["dwell_sec"]), 0.0, 120.0)), 1)
            if "qr_size_cm" in d:
                self.qr_size_cm = round(float(_clamp(float(d["qr_size_cm"]), 6.0, 40.0)), 1)
            if "return_base" in d:
                self.return_base = bool(d["return_base"])
            if "stop_on_qr" in d:
                self.stop_on_qr = bool(d["stop_on_qr"])
        except (OSError, ValueError, TypeError):
            pass

    def _save_config(self):
        if not self.config_path:
            return
        with self.lock:
            payload = {
                "speed": self.speed,
                "approach_dist": self.approach_dist,
                "dwell_sec": self.dwell_sec,
                "qr_size_cm": self.qr_size_cm,
                "return_base": self.return_base,
                "stop_on_qr": self.stop_on_qr,
            }
        tmp = self.config_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
        os.replace(tmp, self.config_path)

    def update_config(self, speed=None, approach_dist=None, dwell_sec=None, qr_size_cm=None, return_base=None, stop_on_qr=None):
        with self.lock:
            if speed is not None:
                self.speed = int(_clamp(int(speed), MIN_PWM, MAX_PWM))
            if approach_dist is not None:
                self.approach_dist = round(float(_clamp(float(approach_dist), 0.40, 1.50)), 2)
            if dwell_sec is not None:
                self.dwell_sec = round(float(_clamp(float(dwell_sec), 0.0, 120.0)), 1)
            if qr_size_cm is not None:
                self.qr_size_cm = round(float(_clamp(float(qr_size_cm), 6.0, 40.0)), 1)
            if return_base is not None:
                self.return_base = bool(return_base)
            if stop_on_qr is not None:
                self.stop_on_qr = bool(stop_on_qr)
        self._save_config()

    # ------------------------------------------------------------ helpers
    def _event(self, text):
        line = time.strftime("%H:%M:%S ") + text
        self.events = (self.events + [line])[-25:]

    def _station_name(self, sid):
        if not sid:
            return ""
        st = self.store.get(sid) if self.store is not None else None
        return st["name"] if st else str(sid)

    def _target_id(self):
        if self.mode != "delivery" or not (0 <= self.route_index < len(self.route)):
            return None
        return self.route[self.route_index]

    def _reset_motion(self):
        self._last_l = 0
        self._last_r = 0
        self._avoid_dir = 0
        self._avoid_since = 0.0
        self._recover_until = 0.0
        self._just_backed = False
        self._stuck_since = None
        self._search_until = 0.0
        self._wait_until = None
        self._leave_until = 0.0
        self._leave_pivot_until = 0.0
        self.cmd = "S"

    def _ramp(self, target_l, target_r):
        if target_l == 0 and target_r == 0:
            self._last_l = 0
            self._last_r = 0
            return "S"
        dl = int(_clamp(target_l - self._last_l, -MAX_STEP, MAX_STEP))
        dr = int(_clamp(target_r - self._last_r, -MAX_STEP, MAX_STEP))
        nl = self._last_l + dl
        nr = self._last_r + dr
        self._last_l = nl
        self._last_r = nr
        return "M,%d,%d" % (nl, nr)

    def _match_target_qr(self, qr_list, target_id):
        if not qr_list or not target_id:
            return None
        t_norm = normalize_qr_text(target_id)
        for q in qr_list:
            q_sid = normalize_qr_text(q.get("station_id") or "")
            q_norm = normalize_qr_text(q.get("norm") or q.get("text") or "")
            if q_sid == t_norm or q_norm == t_norm:
                return q
        return None

    # ------------------------------------------------------------ public controls
    @property
    def active(self):
        with self.lock:
            return self.mode in ("free_nav", "delivery") and self.state not in ("IDLE", "COMPLETED", "PAUSED")

    def start_free_nav(self, speed=None):
        if speed is not None:
            self.update_config(speed=speed)
        with self.lock:
            self._reset_motion()
            self.mode = "free_nav"
            self.state = "CRUISE_SEARCH"
            self.hint = "Erkin avto-harakat faol"
            self._event("Erkin avto-harakat boshlandi (tezlik %d)" % self.speed)
        return self.snapshot()

    def start_mission(self, route, return_base=None, speed=None, dwell_sec=None, approach_dist=None):
        clean_route = []
        for raw in (route or []):
            sid = str(raw or "").strip()
            if not sid:
                continue
            st = self.store.get(sid) if self.store is not None else None
            clean_route.append(st["id"] if st else normalize_qr_text(sid))
        if not clean_route:
            raise ValueError("Kamida bitta bekat tanlang")

        if return_base is not None or speed is not None or dwell_sec is not None or approach_dist is not None:
            self.update_config(
                speed=speed,
                approach_dist=approach_dist,
                dwell_sec=dwell_sec,
                return_base=return_base,
            )

        with self.lock:
            if self.return_base and self.store is not None and self.store.get("BAZA") is not None:
                if clean_route[-1] != "BAZA":
                    clean_route.append("BAZA")
            self._reset_motion()
            self.mode = "delivery"
            self.route = clean_route
            self.route_index = 0
            self.visited = []
            self.state = "CRUISE_SEARCH"
            tname = self._station_name(clean_route[0])
            self.hint = "%s qidirilmoqda" % tname
            self._event("Marshrut boshlandi: " + " → ".join(self._station_name(s) for s in clean_route))
        return self.snapshot(), "%s ga yo'l oldim" % tname

    def goto_station(self, station_id, speed=None, dwell_sec=None, approach_dist=None):
        return self.start_mission([station_id], return_base=False, speed=speed,
                                  dwell_sec=dwell_sec, approach_dist=approach_dist)

    def confirm_continue(self, now=None):
        speech = None
        ts = time.time() if now is None else float(now)
        with self.lock:
            if self.mode != "delivery" or self.state != "ARRIVED_WAIT":
                return False, None
            speech = self._advance_after_wait_locked(ts)
        return True, speech

    def pause(self):
        with self.lock:
            if self.mode in ("free_nav", "delivery") and self.state not in ("IDLE", "COMPLETED", "PAUSED"):
                self._prev_mode = self.mode
                self.state = "PAUSED"
                self._last_l = 0
                self._last_r = 0
                self.cmd = "S"
                self.hint = "Pauza"
                self._event("Pauzaga qo'yildi")
        return self.snapshot()

    def resume(self):
        with self.lock:
            if self.state == "PAUSED":
                self.mode = self._prev_mode
                self.state = "CRUISE_SEARCH"
                self._stuck_since = None
                self._avoid_dir = 0
                self.hint = "Davom etmoqda"
                self._event("Harakat davom ettirildi")
        return self.snapshot()

    def stop(self, reason="O'chiq"):
        with self.lock:
            was_on = self.mode != "off" or self.state not in ("IDLE", "COMPLETED")
            self.mode = "off"
            self.state = "IDLE"
            self.hint = reason
            self._reset_motion()
            if was_on and reason != "O'chiq":
                self._event(reason)
        return was_on

    def _advance_after_wait_locked(self, now):
        self._wait_until = None
        self.route_index += 1
        if self.route_index >= len(self.route):
            self.state = "COMPLETED"
            self.mode = "off"
            self._reset_motion()
            self.hint = "Yetkazib berish yakunlandi"
            self._event("Barcha bekatlar yakunlandi")
            return "Yetkazib berish yakunlandi"
        nxt = self.route[self.route_index]
        nxt_name = self._station_name(nxt)
        self.state = "LEAVE_STATION"
        self._leave_until = now + 0.55
        self._leave_pivot_until = self._leave_until + 1.30
        self._leave_dir = -self._leave_dir if self._leave_dir else 1
        self._stuck_since = None
        self.hint = "Bekatdan chiqmoqda → %s" % nxt_name
        self._event("Keyingi bekat: %s" % nxt_name)
        return "Keyingi bekat: %s ga yo'l oldim" % nxt_name

    # ------------------------------------------------------------ main step
    def step(self, depth_st, guard_scale, stop_dist, qr_list, now=None, blind_blocked=False, vision_st=None):
        """Bitta navigatsiya qadami. Qaytaradi: (cmd_str | None, speech_str | None)."""
        now = time.time() if now is None else float(now)
        speech = None

        with self.lock:
            if self.mode not in ("free_nav", "delivery"):
                return None, None
            if self.state in ("IDLE", "COMPLETED", "PAUSED"):
                return None, None

            # Camera disconnect protection
            if depth_st is None:
                self._reset_motion()
                self.mode = "off"
                self.state = "IDLE"
                self.hint = "HP60C uzildi — avto to'xtatildi"
                self._event(self.hint)
                return "S", "Kamera uzildi, to'xtadim"

            front = float(depth_st.get("front", 4.0))
            cliff = float(depth_st.get("cliff", 4.0))
            blind = float(depth_st.get("blind", 0.0))
            action = str(depth_st.get("nav_action", "FORWARD"))
            angle = float(depth_st.get("best_angle", 0.0))
            bdist = float(depth_st.get("best_dist", front))
            depth_hint = str(depth_st.get("nav_hint", ""))
            sectors = depth_st.get("sectors") or [4.0] * 9
            left_avg = sum(sectors[:4]) / max(1, len(sectors[:4]))
            right_avg = sum(sectors[5:]) / max(1, len(sectors[5:]))

            # Optional RGB 5-sector obstacle fusion
            rgb_active = bool(
                vision_st
                and vision_st.get("ok")
                and vision_st.get("enabled")
                and vision_st.get("fuse_nav")
                and vision_st.get("calibrated")
            )
            v_free = [100] * 5
            v_blk = 45
            v_kp = 1.65
            v_left = 1.0
            v_right = 1.0
            rgb_all_blocked = False
            rgb_center_blocked = False
            if rgb_active:
                raw_free = vision_st.get("free") or [100] * 5
                v_free = [int(x) for x in raw_free[:5]]
                while len(v_free) < 5:
                    v_free.append(100)
                v_blk = int(vision_st.get("block_pct", 45))
                v_kp = float(vision_st.get("kp", 1.65))
                v_left = (v_free[0] * 0.6 + v_free[1] * 0.4) / 100.0
                v_right = (v_free[4] * 0.6 + v_free[3] * 0.4) / 100.0
                rgb_all_blocked = (v_free[1] < v_blk and v_free[2] < v_blk and v_free[3] < v_blk)
                rgb_center_blocked = (v_free[2] < v_blk)

            self.best_angle = round(angle, 1)
            self.best_dist = round(bdist, 2)

            speed = self.speed
            stop_d = float(stop_dist)
            turn_pwm = max(MIN_PWM, int(round(speed * 0.85)))
            slow_turn_pwm = max(MIN_PWM, int(round(speed * 0.78)))

            # 1. ARRIVED_WAIT (hold still until dwell timer expires or manual confirm)
            if self.state == "ARRIVED_WAIT":
                self.cmd = self._ramp(0, 0)
                if self._wait_until is not None and now >= self._wait_until:
                    speech = self._advance_after_wait_locked(now)
                elif self._wait_until is None:
                    tname = self._station_name(self._target_id())
                    self.hint = "%s: yukni olib tasdiqlang" % tname
                else:
                    rem = max(0.0, self._wait_until - now)
                    self.hint = "%s: kutish %.0fs" % (self._station_name(self._target_id()), rem)
                return self.cmd, speech

            # 2. LEAVE_STATION (back up 0.55s then pivot 1.30s toward wider side)
            if self.state == "LEAVE_STATION":
                if now < self._leave_until:
                    self.cmd = self._ramp(-BACK_PWM, -BACK_PWM)
                    return self.cmd, None
                if now < self._leave_pivot_until:
                    d = self._leave_dir
                    if d == 0:
                        d = -1 if left_avg >= right_avg else 1
                        self._leave_dir = d
                    tl, tr = (-turn_pwm, turn_pwm) if d < 0 else (turn_pwm, -turn_pwm)
                    self.cmd = self._ramp(tl, tr)
                    return self.cmd, None
                self.state = "CRUISE_SEARCH"
                self._avoid_dir = 0
                self._just_backed = False
                self._stuck_since = None
                self.hint = "%s qidirilmoqda" % self._station_name(self._target_id())

            # Log non-target QR sightings in delivery mode (throttled)
            target_id = self._target_id()
            target_qr = self._match_target_qr(qr_list, target_id) if self.mode == "delivery" else None

            # 2b. Stop immediately on ANY fresh QR in free_nav (AVTO) when stop_on_qr=True
            if self.mode == "free_nav" and self.stop_on_qr and qr_list:
                fresh = [q for q in qr_list if float(q.get("age", 0.0)) < 1.0]
                if fresh:
                    fresh.sort(key=lambda q: float(q.get("dist", 9.9)))
                    q0 = fresh[0]
                    qname = q0.get("station_name") or q0.get("text") or "QR"
                    self.cmd = self._ramp(0, 0)
                    self._prev_mode = "free_nav"
                    self.state = "PAUSED"
                    self.hint = "QR ko'rindi: %s — to'xtatildi" % qname
                    self._event("QR ko'rindi (%s) — avto to'xtatildi" % qname)
                    return "S", "%s ko'rindi, to'xtadim" % qname

            if self.mode == "delivery" and qr_list:
                t_norm = normalize_qr_text(target_id) if target_id else ""
                for q in qr_list:
                    qn = normalize_qr_text(q.get("norm") or q.get("text") or "")
                    if qn and qn != t_norm and now - self._last_seen_other.get(qn, 0.0) > 8.0:
                        self._last_seen_other[qn] = now
                        label = q.get("station_name") or q.get("text") or qn
                        self._event("Ko'rindi (boshqa bekat): %s (%.2fm)" % (label, float(q.get("dist", 0.0))))

            # 3. ARRIVAL CHECK (delivery mode: immediate stop_on_qr or direct/wall-is-station)
            if target_qr is not None:
                qr_dist = float(target_qr.get("dist", 4.0))
                qr_cx = float(target_qr.get("cx", 0.0))
                qr_age = float(target_qr.get("age", 0.0))
                self._last_qr_cx = qr_cx
                self._last_qr_seen_t = now
                if self.stop_on_qr and qr_age < 1.0:
                    return self._enter_arrived_locked(target_id, now)
                arrived_direct = (
                    qr_dist <= self.approach_dist
                    or (qr_dist <= self.approach_dist + 0.35 and front <= self.approach_dist)
                )
                arrived_wall = (
                    (guard_scale == 0.0 or front < stop_d)
                    and qr_age < 1.0
                    and qr_dist <= self.approach_dist + 0.35
                    and cliff >= stop_d + 0.15
                )
                if arrived_direct or arrived_wall:
                    return self._enter_arrived_locked(target_id, now)

            # 4. Stuck watchdog (when continuously avoiding/recovering)
            if self.state in ("AVOID_OBSTACLE", "RECOVER_BACK"):
                if self._stuck_since is None:
                    self._stuck_since = now
                elif now - self._stuck_since > 12.0:
                    self._prev_mode = self.mode
                    self.state = "PAUSED"
                    self.cmd = self._ramp(0, 0)
                    self.hint = "Yo'l to'silgan — yordam kerak"
                    self._event(self.hint)
                    return self.cmd, "Yo'l to'silgan, yordam kerak"
            else:
                self._stuck_since = None

            # 5. RECOVER_BACK (gentle reverse out of dead-end / blind zone)
            if self.state == "RECOVER_BACK":
                if now < self._recover_until:
                    self.hint = "Orqaga qaytib yo'l ochmoqda"
                    self.cmd = self._ramp(-BACK_PWM, -BACK_PWM)
                    return self.cmd, None
                self._just_backed = True
                self.state = "AVOID_OBSTACLE"
                self._avoid_since = now
                if self._avoid_dir == 0:
                    self._avoid_dir = self._choose_avoid_dir(left_avg, right_avg)

            # 6. Check whether obstacle/cliff forces avoidance
            near_target_qr = (
                target_qr is not None
                and float(target_qr.get("dist", 4.0)) <= self.approach_dist + 0.45
            )
            rgb_force_avoid = rgb_active and rgb_all_blocked and not near_target_qr
            need_avoid = (
                guard_scale == 0.0
                or action == "TURN_AROUND"
                or cliff < stop_d + 0.15
                or rgb_force_avoid
            )
            if self.state != "AVOID_OBSTACLE" and need_avoid:
                if (front < 0.45 or blind_blocked) and not self._just_backed:
                    self.state = "RECOVER_BACK"
                    self._recover_until = now + 0.55
                    self._avoid_dir = (-1 if v_left >= v_right else 1) if rgb_force_avoid else self._choose_avoid_dir(left_avg, right_avg)
                    self._stuck_since = now if self._stuck_since is None else self._stuck_since
                    self.hint = "Ko'r zona — orqaga qaytmoqda"
                    self.cmd = self._ramp(-BACK_PWM, -BACK_PWM)
                    return self.cmd, None
                self.state = "AVOID_OBSTACLE"
                self._avoid_since = now
                self._avoid_dir = (-1 if v_left >= v_right else 1) if rgb_force_avoid else self._choose_avoid_dir(left_avg, right_avg)
                if self._stuck_since is None:
                    self._stuck_since = now

            # 7. AVOID_OBSTACLE (anti-oscillation committed pivot)
            if self.state == "AVOID_OBSTACLE":
                rgb_clear = (not rgb_active) or (v_free[2] >= min(85, v_blk + 6))
                clear = (
                    front >= stop_d + 0.30
                    and bdist >= stop_d + 0.45
                    and cliff >= stop_d + 0.20
                    and guard_scale > 0.0
                    and rgb_clear
                )
                if clear:
                    self._avoid_dir = 0
                    self._just_backed = False
                    self._stuck_since = None
                    self.state = "APPROACH_QR" if target_qr is not None else "CRUISE_SEARCH"
                elif now - self._avoid_since > 4.5:
                    # Flip strategy once with short backup if not just backed
                    self._avoid_since = now
                    self._avoid_dir = -self._avoid_dir if self._avoid_dir else 1
                    if not self._just_backed:
                        self.state = "RECOVER_BACK"
                        self._recover_until = now + 0.55
                        self.hint = "Qayta urinish: orqaga"
                        self.cmd = self._ramp(-BACK_PWM, -BACK_PWM)
                        return self.cmd, None
                    self._just_backed = False
                else:
                    side_txt = "chapga" if self._avoid_dir < 0 else "o'ngga"
                    self.hint = "To'siqdan %s aylanmoqda (%.2fm)" % (side_txt, front)
                    tl, tr = (-turn_pwm, turn_pwm) if self._avoid_dir < 0 else (turn_pwm, -turn_pwm)
                    self.cmd = self._ramp(tl, tr)
                    return self.cmd, None

            # 8. APPROACH_QR (delivery visual servoing)
            if self.mode == "delivery" and target_qr is not None:
                self.state = "APPROACH_QR"
                qr_dist = float(target_qr.get("dist", 2.0))
                qr_cx = float(target_qr.get("cx", 0.0))
                tname = self._station_name(target_id)
                self.hint = "%s ga yaqinlashmoqda (%.2fm, x=%+.2f)" % (tname, qr_dist, qr_cx)
                if abs(qr_cx) > 0.38:
                    tl, tr = (-slow_turn_pwm, slow_turn_pwm) if qr_cx < 0 else (slow_turn_pwm, -slow_turn_pwm)
                    self.cmd = self._ramp(tl, tr)
                    return self.cmd, None
                # Scale forward speed smoothly near target
                if qr_dist < 1.35:
                    frac = max(0.0, (qr_dist - self.approach_dist) / max(0.2, 1.35 - self.approach_dist))
                    base = int(round(MIN_PWM + (speed * 0.85 - MIN_PWM) * frac))
                else:
                    base = int(round(speed * (0.85 if guard_scale < 1.0 else 0.92)))
                base = int(_clamp(base, MIN_PWM, MAX_PWM))
                diff = int(round(qr_cx * 55.0))
                l_pwm = _clamp_wheel(base + diff, allow_soft=True)
                r_pwm = _clamp_wheel(base - diff, allow_soft=True)
                self.cmd = self._ramp(l_pwm, r_pwm)
                return self.cmd, None

            # 9. If target QR just disappeared during APPROACH_QR, do gentle SEARCH_SCAN
            if self.mode == "delivery" and self.state == "APPROACH_QR":
                self.state = "SEARCH_SCAN"
                self._search_until = now + 3.5

            if self.state == "SEARCH_SCAN":
                if now < self._search_until:
                    d = -1 if self._last_qr_cx < 0 else 1
                    self.hint = "%s qidirib aylanmoqda" % self._station_name(target_id)
                    tl, tr = (-slow_turn_pwm, slow_turn_pwm) if d < 0 else (slow_turn_pwm, -slow_turn_pwm)
                    self.cmd = self._ramp(tl, tr)
                    return self.cmd, None
                self.state = "CRUISE_SEARCH"

            # 10. CRUISE_SEARCH (improved VFH proportional steering)
            self.state = "CRUISE_SEARCH"
            if self.mode == "delivery":
                self.hint = "%s qidirilmoqda · %s" % (self._station_name(target_id), depth_hint or "yurmoqda")
            else:
                self.hint = depth_hint or "To'g'riga ochiq"

            if action == "FORWARD":
                if rgb_active and rgb_center_blocked:
                    turn_left = v_left >= v_right
                    self.hint = "RGB to'siqdan %s aylanmoqda (C=%d%%)" % ("chapga" if turn_left else "o'ngga", v_free[2])
                    if v_free[2] < max(18, v_blk - 18):
                        l_pwm, r_pwm = (-turn_pwm, turn_pwm) if turn_left else (turn_pwm, -turn_pwm)
                    else:
                        outer = int(_clamp(speed + 18, MIN_PWM, MAX_PWM))
                        inner = int(_clamp(speed - 42, 85, MAX_PWM))
                        l_pwm, r_pwm = (inner, outer) if turn_left else (outer, inner)
                else:
                    base = int(round(speed * (0.86 if guard_scale < 1.0 else 1.0)))
                    base = int(_clamp(base, MIN_PWM, MAX_PWM))
                    rgb_diff = 0
                    if rgb_active:
                        rgb_diff = int(_clamp(round((v_right - v_left) * v_kp * 24.0), -35, 35))
                    diff = int(round(angle * 1.6)) + rgb_diff
                    l_pwm = _clamp_wheel(base + diff, allow_soft=True)
                    r_pwm = _clamp_wheel(base - diff, allow_soft=True)
            else:
                turn_left = (action == "LEFT")
                if front < stop_d + 0.22 or abs(angle) > 22.0:
                    l_pwm, r_pwm = (-turn_pwm, turn_pwm) if turn_left else (turn_pwm, -turn_pwm)
                else:
                    # Gentle curve allowing inner wheel down to 85 PWM
                    outer = int(_clamp(speed + 20, MIN_PWM, MAX_PWM))
                    inner = int(_clamp(speed - 38, 85, MAX_PWM))
                    l_pwm, r_pwm = (inner, outer) if turn_left else (outer, inner)

            self.cmd = self._ramp(l_pwm, r_pwm)
            return self.cmd, None

    def _choose_avoid_dir(self, left_avg, right_avg):
        if abs(left_avg - right_avg) < 0.12 and self.mode == "delivery" and abs(self._last_qr_cx) > 0.1:
            return -1 if self._last_qr_cx < 0 else 1
        return -1 if left_avg >= right_avg else 1

    def _enter_arrived_locked(self, target_id, now):
        tname = self._station_name(target_id)
        self.state = "ARRIVED_WAIT"
        self.cmd = self._ramp(0, 0)
        self.visited.append({"id": target_id, "name": tname, "time": time.strftime("%H:%M:%S")})
        dwell = self.dwell_sec
        st = self.store.get(target_id) if self.store is not None else None
        if st is not None and "dwell" in st and target_id == "BAZA":
            dwell = 0.0
        if dwell > 0:
            self._wait_until = now + dwell
            self.hint = "%s: kutish %.0fs" % (tname, dwell)
        else:
            self._wait_until = None
            self.hint = "%s: yukni olib tasdiqlang" % tname
        self._event("Yetib keldi: %s" % tname)
        return "S", "%s ga yetib keldim. Yukni oling." % tname

    def snapshot(self):
        with self.lock:
            rem = 0.0
            if self.state == "ARRIVED_WAIT" and self._wait_until is not None:
                rem = max(0.0, round(self._wait_until - time.time(), 1))
            target_id = self._target_id()
            return {
                "mode": self.mode,
                "state": self.state,
                "hint": self.hint,
                "cmd": self.cmd,
                "speed": self.speed,
                "approach_dist": self.approach_dist,
                "dwell_sec": self.dwell_sec,
                "qr_size_cm": self.qr_size_cm,
                "return_base": self.return_base,
                "stop_on_qr": self.stop_on_qr,
                "route": list(self.route),
                "route_names": [self._station_name(s) for s in self.route],
                "route_index": self.route_index,
                "target_id": target_id,
                "target_name": self._station_name(target_id),
                "wait_remaining": rem,
                "manual_confirm": self.state == "ARRIVED_WAIT" and self._wait_until is None,
                "visited": list(self.visited[-12:]),
                "events": list(self.events[-12:]),
                "best_angle": self.best_angle,
                "best_dist": self.best_dist,
            }
