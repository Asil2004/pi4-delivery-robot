# -*- coding: utf-8 -*-
"""Direct Raspberry Pi 4 GPIO (lgpio) motor bridge for 2x BTS7960 (IBT-2).

Supports RPWM/LPWM-only wiring (R_EN + L_EN + VCC tied to 5V) using boot-safe
LOW-default GPIOs:
  - Left  RPWM: GPIO 17 (Pin 11)
  - Left  LPWM: GPIO 27 (Pin 13)
  - Right RPWM: GPIO 22 (Pin 15)
  - Right LPWM: GPIO 23 (Pin 16)

Strict always-LOW safety:
  - Claims all 4 pins as output LOW (0V) on start().
  - Never drives RPWM and LPWM of the same motor HIGH at the same time.
  - Watchdog forces all 4 pins LOW if no motor command arrives within watchdog_s.
  - stop() / atexit / reload forces all 4 pins LOW, frees GPIOs, and closes handle.
"""
import atexit
from collections import deque
import json
import os
import re
import threading
import time


DEFAULT_PINS = {
    "l_rpwm": 17,
    "l_lpwm": 27,
    "r_rpwm": 22,
    "r_lpwm": 23,
}


def _clamp_int(val, lo, hi):
    return max(lo, min(hi, int(val)))


def _clamp_float(val, lo, hi):
    return max(lo, min(hi, float(val)))


class GpioMotorBridge:
    """Thread-safe drop-in replacement for EspBridge driving 2x BTS7960 via lgpio."""

    DRIVE_PERIOD = 0.1
    DRIVE_LEASE = 1.2

    def __init__(
        self,
        cfg_path=None,
        l_rpwm=17,
        l_lpwm=27,
        r_rpwm=22,
        r_lpwm=23,
        pwm_hz=1000,
        watchdog_s=0.75,
        invert_left=False,
        invert_right=False,
        swap_lr=False,
        chip=0,
        gpio_lib=None,
    ):
        self.lock = threading.Lock()
        self.hw_lock = threading.Lock()
        self.cfg_path = cfg_path
        self._gpio_lib = gpio_lib
        self._handle = None
        self._claimed = []
        self._atexit_registered = False

        self.l_rpwm = int(l_rpwm)
        self.l_lpwm = int(l_lpwm)
        self.r_rpwm = int(r_rpwm)
        self.r_lpwm = int(r_lpwm)
        self.pwm_hz = _clamp_int(pwm_hz, 100, 5000)
        self.watchdog_s = _clamp_float(watchdog_s, 0.05, 10.0)
        self.invert_left = bool(invert_left)
        self.invert_right = bool(invert_right)
        self.swap_lr = bool(swap_lr)
        self.chip = int(chip)

        if self.cfg_path and os.path.exists(self.cfg_path):
            self._load_cfg()

        self.port = self._port_label()
        self.running = False
        self._drive_thread = None
        self._wd_thread = None

        self.connected = False
        self.error = None
        self.left = 0
        self.right = 0
        self._raw_left = 0
        self._raw_right = 0
        self._slow_scale = 1.0
        self.mode = "STOP"
        self.yaw = None
        self.last_rx = 0.0
        self.last_cmd_mono = 0.0
        self.log = []

        self.drive_lock = threading.Lock()
        self.drive = None
        self.drive_filter = None
        self._ended_drives = deque(maxlen=16)

    def _port_label(self):
        return f"GPIO {self.l_rpwm},{self.l_lpwm} / {self.r_rpwm},{self.r_lpwm}"

    def _pins_list(self):
        return [self.l_rpwm, self.l_lpwm, self.r_rpwm, self.r_lpwm]

    def _load_cfg(self):
        try:
            with open(self.cfg_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            if not isinstance(data, dict):
                return
            for k in ("l_rpwm", "l_lpwm", "r_rpwm", "r_lpwm"):
                if k in data and data[k] is not None:
                    setattr(self, k, int(data[k]))
            if "pwm_hz" in data and data["pwm_hz"] is not None:
                self.pwm_hz = _clamp_int(data["pwm_hz"], 100, 5000)
            if "watchdog_s" in data and data["watchdog_s"] is not None:
                self.watchdog_s = _clamp_float(data["watchdog_s"], 0.05, 10.0)
            if "chip" in data and data["chip"] is not None:
                self.chip = int(data["chip"])
            for k in ("invert_left", "invert_right", "swap_lr"):
                if k in data and data[k] is not None:
                    setattr(self, k, bool(data[k]))
        except Exception:
            pass

    def _save_cfg(self):
        if not self.cfg_path:
            return
        payload = {
            "driver": "gpio",
            "chip": self.chip,
            "l_rpwm": self.l_rpwm,
            "l_lpwm": self.l_lpwm,
            "r_rpwm": self.r_rpwm,
            "r_lpwm": self.r_lpwm,
            "pwm_hz": self.pwm_hz,
            "watchdog_s": self.watchdog_s,
            "invert_left": self.invert_left,
            "invert_right": self.invert_right,
            "swap_lr": self.swap_lr,
        }
        tmp = self.cfg_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)
        os.replace(tmp, self.cfg_path)

    def _add_log(self, msg):
        line = time.strftime("%H:%M:%S ") + msg
        with self.lock:
            self.log = (self.log + [line])[-40:]

    def _resolve_lib(self):
        if self._gpio_lib is not None:
            return self._gpio_lib
        import lgpio  # noqa: PLC0415
        self._gpio_lib = lgpio
        return lgpio

    def _pin_low(self, pin):
        lib = self._gpio_lib
        h = self._handle
        if lib is None or h is None:
            return
        try:
            lib.tx_pwm(h, pin, 0, 0)
        except Exception:
            pass
        try:
            lib.gpio_write(h, pin, 0)
        except Exception:
            pass

    def _all_low_locked(self):
        for pin in self._claimed or self._pins_list():
            self._pin_low(pin)

    def _apply_wheel_locked(self, rpwm, lpwm, val):
        lib = self._gpio_lib
        h = self._handle
        if lib is None or h is None:
            return
        val = _clamp_int(val, -255, 255)
        if val == 0:
            self._pin_low(rpwm)
            self._pin_low(lpwm)
        elif val > 0:
            # Always drop opposite direction LOW before energizing forward PWM.
            self._pin_low(lpwm)
            duty_pct = (val / 255.0) * 100.0
            lib.tx_pwm(h, rpwm, self.pwm_hz, duty_pct)
        else:
            self._pin_low(rpwm)
            duty_pct = (-val / 255.0) * 100.0
            lib.tx_pwm(h, lpwm, self.pwm_hz, duty_pct)

    def _apply_pair_locked(self, raw_l, raw_r):
        scaled_l = _clamp_int(round(raw_l * self._slow_scale), -255, 255)
        scaled_r = _clamp_int(round(raw_r * self._slow_scale), -255, 255)
        hw_l, hw_r = (scaled_r, scaled_l) if self.swap_lr else (scaled_l, scaled_r)
        if self.invert_left:
            hw_l = -hw_l
        if self.invert_right:
            hw_r = -hw_r
        self._apply_wheel_locked(self.l_rpwm, self.l_lpwm, hw_l)
        self._apply_wheel_locked(self.r_rpwm, self.r_lpwm, hw_r)
        return scaled_l, scaled_r

    def start(self):
        with self.hw_lock:
            if self._handle is not None:
                return
            try:
                lib = self._resolve_lib()
                h = lib.gpiochip_open(self.chip)
                self._handle = h
                claimed = []
                for pin in self._pins_list():
                    lib.gpio_claim_output(h, pin, 0)
                    claimed.append(pin)
                self._claimed = claimed
                self._all_low_locked()
            except Exception as e:
                if self._handle is not None and self._gpio_lib is not None:
                    for pin in self._claimed:
                        try:
                            self._pin_low(pin)
                            self._gpio_lib.gpio_free(self._handle, pin)
                        except Exception:
                            pass
                    try:
                        self._gpio_lib.gpiochip_close(self._handle)
                    except Exception:
                        pass
                self._handle = None
                self._claimed = []
                with self.lock:
                    self.connected = False
                    self.error = str(e)
                self._add_log(f"GPIO xato: {e}")
                return

        if not self._atexit_registered:
            atexit.register(self.stop)
            self._atexit_registered = True

        self.running = True
        with self.lock:
            self.connected = True
            self.error = None
            self.left = 0
            self.right = 0
            self._raw_left = 0
            self._raw_right = 0
            self.mode = "STOP"
            self.port = self._port_label()
            self.last_rx = time.time()
            self.last_cmd_mono = time.monotonic()

        self._add_log(f"GPIO BTS7960 ulandi ({self.port}, LOW)")
        self._drive_thread = threading.Thread(target=self._drive_loop, name="gpio-drive", daemon=True)
        self._wd_thread = threading.Thread(target=self._watchdog_loop, name="gpio-wd", daemon=True)
        self._drive_thread.start()
        self._wd_thread.start()

    def stop(self):
        self.running = False
        self.end_drive()
        with self.hw_lock:
            h = self._handle
            lib = self._gpio_lib
            if h is not None and lib is not None:
                self._all_low_locked()
                for pin in list(self._claimed):
                    try:
                        lib.gpio_free(h, pin)
                    except Exception:
                        pass
                try:
                    lib.gpiochip_close(h)
                except Exception:
                    pass
            self._handle = None
            self._claimed = []
        with self.lock:
            self.connected = False
            self.left = 0
            self.right = 0
            self._raw_left = 0
            self._raw_right = 0
            self.mode = "STOP"
        t_cur = threading.current_thread()
        if self._drive_thread and self._drive_thread is not t_cur:
            self._drive_thread.join(1.0)
        if self._wd_thread and self._wd_thread is not t_cur:
            self._wd_thread.join(1.0)

    def set_port(self, new_port):
        # No-op for direct GPIO backend (kept for EspBridge API compatibility).
        return

    def configure(self, data):
        if not isinstance(data, dict):
            return
        changed_dir = False
        with self.hw_lock:
            if "invert_left" in data and data["invert_left"] is not None:
                nv = bool(data["invert_left"])
                if nv != self.invert_left:
                    self.invert_left = nv
                    changed_dir = True
            if "invert_right" in data and data["invert_right"] is not None:
                nv = bool(data["invert_right"])
                if nv != self.invert_right:
                    self.invert_right = nv
                    changed_dir = True
            if "swap_lr" in data and data["swap_lr"] is not None:
                nv = bool(data["swap_lr"])
                if nv != self.swap_lr:
                    self.swap_lr = nv
                    changed_dir = True
            if "pwm_hz" in data and data["pwm_hz"] is not None:
                self.pwm_hz = _clamp_int(data["pwm_hz"], 100, 5000)
            if changed_dir and self._handle is not None:
                self._all_low_locked()
            self._save_cfg()
        if changed_dir:
            with self.lock:
                self.left = 0
                self.right = 0
                self._raw_left = 0
                self._raw_right = 0
                self.mode = "STOP"
            self._add_log("GPIO yo'nalish o'zgardi -> STOP")

    def set_drive(self, drive_id, cmd):
        with self.drive_lock:
            if drive_id in self._ended_drives:
                return True, "Eskirgan buyruq"
            if self.drive is not None and self.drive[0] != drive_id:
                self._ended_drives.append(self.drive[0])
            first = self.drive is None or self.drive[1] != cmd
            self.drive = (drive_id, cmd, time.monotonic() + self.DRIVE_LEASE)
            if first:
                return self.send(self._filtered(cmd))
            return self.connected, "OK" if self.connected else "GPIO ulanmagan"

    def end_drive(self, drive_id=None):
        with self.drive_lock:
            if drive_id:
                self._ended_drives.append(drive_id)
            if self.drive is not None:
                self._ended_drives.append(self.drive[0])
            self.drive = None

    def _drive_loop(self):
        while self.running:
            time.sleep(self.DRIVE_PERIOD)
            with self.drive_lock:
                if self.drive is None:
                    continue
                if time.monotonic() > self.drive[2]:
                    self.drive = None
                    self.send("S")
                else:
                    self.send(self._filtered(self.drive[1]))

    def _watchdog_loop(self):
        while self.running:
            time.sleep(0.05)
            with self.lock:
                active = (self.left != 0 or self.right != 0)
                age = time.monotonic() - self.last_cmd_mono
            if active and age > self.watchdog_s:
                with self.hw_lock:
                    if self._handle is not None:
                        self._all_low_locked()
                with self.lock:
                    self.left = 0
                    self.right = 0
                    self._raw_left = 0
                    self._raw_right = 0
                    self.mode = "STOP"
                    self.last_rx = time.time()
                self._add_log("GPIO watchdog -> STOP")

    def _filtered(self, cmd):
        try:
            if self.drive_filter is not None and self.drive_filter(cmd):
                return "M,0,0"
        except Exception:
            pass
        return cmd

    def _set_raw_motors(self, raw_l, raw_r):
        raw_l = _clamp_int(raw_l, -255, 255)
        raw_r = _clamp_int(raw_r, -255, 255)
        with self.hw_lock:
            if self._handle is None:
                return False, "GPIO ulanmagan"
            if raw_l == 0 and raw_r == 0:
                self._all_low_locked()
                scaled_l, scaled_r = 0, 0
            else:
                scaled_l, scaled_r = self._apply_pair_locked(raw_l, raw_r)
        now = time.time()
        with self.lock:
            self._raw_left = raw_l
            self._raw_right = raw_r
            self.left = scaled_l
            self.right = scaled_r
            self.mode = "STOP" if (scaled_l == 0 and scaled_r == 0) else "MANUAL"
            self.last_rx = now
            self.last_cmd_mono = time.monotonic()
        return True, "OK"

    def send(self, cmd):
        cmd = (cmd or "").strip()
        if not cmd:
            return False, "Bo'sh buyruq"
        up = cmd.upper()

        if up == "PING":
            with self.lock:
                ok = self.connected
                self.last_rx = time.time()
            return ok, "PONG (GPIO)" if ok else "GPIO ulanmagan"

        if up == "READ":
            with self.lock:
                msg = f"L:{self.left} R:{self.right} MODE:{self.mode}"
                ok = self.connected
                self.last_rx = time.time()
            return ok, msg

        if up in ("S", "STOP"):
            ok, msg = self._set_raw_motors(0, 0)
            self._add_log("GPIO <- STOP")
            return ok, "OK:STOP" if ok else msg

        m = re.match(r"^[MmVv][, ]\s*(-?\d+)\s*[, ]\s*(-?\d+)\s*$", cmd)
        if m:
            return self._set_raw_motors(int(m.group(1)), int(m.group(2)))

        ms = re.match(r"^SLOW[, ]\s*([+-]?\d+(?:\.\d+)?)\s*$", up)
        if ms:
            scale = _clamp_float(ms.group(1), 0.0, 1.0)
            with self.hw_lock:
                if self._handle is None:
                    return False, "GPIO ulanmagan"
                self._slow_scale = scale
                raw_l, raw_r = self._raw_left, self._raw_right
                if scale <= 0.0 or (raw_l == 0 and raw_r == 0):
                    self._all_low_locked()
                    scaled_l, scaled_r = 0, 0
                else:
                    scaled_l, scaled_r = self._apply_pair_locked(raw_l, raw_r)
            with self.lock:
                self.left = scaled_l
                self.right = scaled_r
                if scaled_l == 0 and scaled_r == 0:
                    self.mode = "STOP"
                self.last_rx = time.time()
                self.last_cmd_mono = time.monotonic()
            return True, "OK"

        md = re.match(r"^([FBLR])(?:[, ]\s*(\d+))?$", up)
        if md:
            d = md.group(1)
            spd = _clamp_int(md.group(2) if md.group(2) is not None else 160, 0, 255)
            if d == "F":
                return self._set_raw_motors(spd, spd)
            if d == "B":
                return self._set_raw_motors(-spd, -spd)
            if d == "L":
                return self._set_raw_motors(-spd, spd)
            if d == "R":
                return self._set_raw_motors(spd, -spd)

        return True, "OK"

    def snapshot(self):
        with self.lock:
            return {
                "connected": self.connected,
                "port": self.port,
                "left": self.left,
                "right": self.right,
                "mode": self.mode,
                "yaw": self.yaw,
                "age": round(time.time() - self.last_rx, 2) if self.last_rx else None,
                "error": self.error,
                "log": list(self.log[-15:]),
                "driver": "gpio",
                "pins": {
                    "l_rpwm": self.l_rpwm,
                    "l_lpwm": self.l_lpwm,
                    "r_rpwm": self.r_rpwm,
                    "r_lpwm": self.r_lpwm,
                },
                "pwm_hz": self.pwm_hz,
                "invert_left": self.invert_left,
                "invert_right": self.invert_right,
                "swap_lr": self.swap_lr,
            }
