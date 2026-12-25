# -*- coding: utf-8 -*-
"""QR-code bekat boshqaruvi:
  - Tashqi kutubxonasiz ISO/IEC 18004 QR generator (Byte mode, ECC M, v1-v4, 62 baytgacha)
  - A4 chop etiladigan QR plakat sahifasi
  - StationStore (stations.json)
  - QrStationDetector (4K kamera asosiy + HP60C zaxira)
"""
import html
import json
import os
import re
import threading
import time

import numpy as np

try:
    import cv2
except ImportError:          # pragma: no cover
    cv2 = None


# ------------------------------------------------------------------ QR generator (ECC Level M, v1..v4)
# (version, size, total_data_cw, ec_cw_per_block, num_blocks, data_cw_per_block, align_coords)
_QR_SPECS = (
    (1, 21, 16, 10, 1, 16, ()),
    (2, 25, 28, 16, 1, 28, (6, 18)),
    (3, 29, 44, 26, 1, 44, (6, 22)),
    (4, 33, 64, 18, 2, 32, (6, 26)),
)

_GF_EXP = [0] * 512
_GF_LOG = [0] * 256


def _init_gf():
    x = 1
    for i in range(255):
        _GF_EXP[i] = x
        _GF_LOG[x] = i
        x <<= 1
        if x & 0x100:
            x ^= 0x11D
    for i in range(255, 512):
        _GF_EXP[i] = _GF_EXP[i - 255]


_init_gf()


def _gf_mul(a, b):
    if a == 0 or b == 0:
        return 0
    return _GF_EXP[_GF_LOG[a] + _GF_LOG[b]]


def _rs_generator(degree):
    poly = [1]
    for i in range(degree):
        nxt = [0] * (len(poly) + 1)
        root = _GF_EXP[i]
        for j, coef in enumerate(poly):
            nxt[j] ^= coef
            nxt[j + 1] ^= _gf_mul(coef, root)
        poly = nxt
    return poly


def _rs_encode(data, ec_len):
    gen = _rs_generator(ec_len)
    rem = list(data) + [0] * ec_len
    for i in range(len(data)):
        factor = rem[i]
        if factor != 0:
            for j in range(1, len(gen)):
                rem[i + j] ^= _gf_mul(gen[j], factor)
    return rem[len(data):]


def _pick_spec(data_bytes):
    n = len(data_bytes)
    for spec in _QR_SPECS:
        max_bytes = spec[2] - 2  # 4-bit mode + 8-bit length + up to 4-bit term fits within 16 bits
        if n <= max_bytes:
            return spec
    raise ValueError("QR matni juda uzun (maks 62 bayt): %d" % n)


def _encode_codewords(data_bytes, total_data_cw):
    bits = []

    def push(val, width):
        for shift in range(width - 1, -1, -1):
            bits.append((val >> shift) & 1)

    push(0b0100, 4)                # Byte mode
    push(len(data_bytes), 8)       # 8-bit char count (v1..v9)
    for b in data_bytes:
        push(b, 8)

    cap_bits = total_data_cw * 8
    term_len = min(4, cap_bits - len(bits))
    for _ in range(term_len):
        bits.append(0)
    while len(bits) % 8 != 0:
        bits.append(0)

    cw = []
    for i in range(0, len(bits), 8):
        byte = 0
        for j in range(8):
            byte = (byte << 1) | bits[i + j]
        cw.append(byte)

    pads = (0xEC, 0x11)
    idx = 0
    while len(cw) < total_data_cw:
        cw.append(pads[idx & 1])
        idx += 1
    return cw


def _interleave(data_cw, ec_len, num_blocks, data_per_block):
    data_blocks = []
    ec_blocks = []
    for b in range(num_blocks):
        blk = data_cw[b * data_per_block:(b + 1) * data_per_block]
        data_blocks.append(blk)
        ec_blocks.append(_rs_encode(blk, ec_len))
    out = []
    for i in range(data_per_block):
        for blk in data_blocks:
            out.append(blk[i])
    for i in range(ec_len):
        for blk in ec_blocks:
            out.append(blk[i])
    return out


def _mask_bit(mask_id, r, c):
    if mask_id == 0:
        return (r + c) % 2 == 0
    if mask_id == 1:
        return r % 2 == 0
    if mask_id == 2:
        return c % 3 == 0
    if mask_id == 3:
        return (r + c) % 3 == 0
    if mask_id == 4:
        return ((r // 2) + (c // 3)) % 2 == 0
    if mask_id == 5:
        return ((r * c) % 2) + ((r * c) % 3) == 0
    if mask_id == 6:
        return (((r * c) % 2) + ((r * c) % 3)) % 2 == 0
    return (((r + c) % 2) + ((r * c) % 3)) % 2 == 0


def _format_bits(mask_id):
    # ECC Level M = 0b00
    data = (0b00 << 3) | (mask_id & 0x7)
    val = data << 10
    poly = 0x537
    for i in range(14, 9, -1):
        if val & (1 << i):
            val ^= poly << (i - 10)
    return ((data << 10) | val) ^ 0x5412


def _penalty(mat):
    n = len(mat)
    score = 0
    # Rule 1: runs of 5+ same color in rows and columns
    for r in range(n):
        run = 1
        row = mat[r]
        for c in range(1, n):
            if row[c] == row[c - 1]:
                run += 1
            else:
                if run >= 5:
                    score += run - 2
                run = 1
        if run >= 5:
            score += run - 2
    for c in range(n):
        run = 1
        for r in range(1, n):
            if mat[r][c] == mat[r - 1][c]:
                run += 1
            else:
                if run >= 5:
                    score += run - 2
                run = 1
        if run >= 5:
            score += run - 2
    # Rule 2: 2x2 same-color blocks
    for r in range(n - 1):
        r0, r1 = mat[r], mat[r + 1]
        for c in range(n - 1):
            v = r0[c]
            if v == r0[c + 1] == r1[c] == r1[c + 1]:
                score += 3
    # Rule 3: finder-like patterns
    pat1 = (1, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0)
    pat2 = (0, 0, 0, 0, 1, 0, 1, 1, 1, 0, 1)
    for r in range(n):
        row = tuple(mat[r])
        for c in range(n - 10):
            seg = row[c:c + 11]
            if seg == pat1 or seg == pat2:
                score += 40
    for c in range(n):
        col = tuple(mat[r][c] for r in range(n))
        for r in range(n - 10):
            seg = col[r:r + 11]
            if seg == pat1 or seg == pat2:
                score += 40
    # Rule 4: dark module ratio
    dark = sum(sum(row) for row in mat)
    total = n * n
    k = abs((dark * 20 - total * 10) // total)
    score += k * 10
    return score


def _place_format(mat, fmt):
    n = len(mat)
    # Around top-left finder
    for i in range(6):
        mat[8][i] = (fmt >> (14 - i)) & 1
    mat[8][7] = (fmt >> 8) & 1
    mat[8][8] = (fmt >> 7) & 1
    mat[7][8] = (fmt >> 6) & 1
    for i in range(6):
        mat[5 - i][8] = (fmt >> (5 - i)) & 1
    # Bottom-left & top-right
    for i in range(7):
        mat[n - 1 - i][8] = (fmt >> (14 - i)) & 1
    mat[n - 8][8] = 1  # dark module
    for i in range(8):
        mat[8][n - 8 + i] = (fmt >> (7 - i)) & 1


def qr_matrix(text, quiet=4):
    """ISO/IEC 18004 QR matritsa (1=qora, 0=oq). ECC Level M, Byte mode, v1..v4."""
    raw = str(text or "").encode("utf-8")
    if not raw:
        raise ValueError("QR matni bo'sh bo'lishi mumkin emas")
    version, size, total_data_cw, ec_len, num_blocks, data_per_block, align = _QR_SPECS[0]
    version, size, total_data_cw, ec_len, num_blocks, data_per_block, align = _pick_spec(raw)

    data_cw = _encode_codewords(raw, total_data_cw)
    all_cw = _interleave(data_cw, ec_len, num_blocks, data_per_block)
    bitstream = []
    for byte in all_cw:
        for shift in range(7, -1, -1):
            bitstream.append((byte >> shift) & 1)

    base = [[0] * size for _ in range(size)]
    reserved = [[False] * size for _ in range(size)]

    def set_fn(r, c, val):
        base[r][c] = 1 if val else 0
        reserved[r][c] = True

    def place_finder(r0, c0):
        for dr in range(-1, 8):
            for dc in range(-1, 8):
                r, c = r0 + dr, c0 + dc
                if 0 <= r < size and 0 <= c < size:
                    in_outer = 0 <= dr <= 6 and 0 <= dc <= 6
                    if not in_outer:
                        set_fn(r, c, 0)
                    else:
                        border = dr in (0, 6) or dc in (0, 6)
                        core = 2 <= dr <= 4 and 2 <= dc <= 4
                        set_fn(r, c, 1 if (border or core) else 0)

    place_finder(0, 0)
    place_finder(0, size - 7)
    place_finder(size - 7, 0)

    # Timing patterns
    for i in range(8, size - 8):
        val = 1 if (i % 2 == 0) else 0
        set_fn(6, i, val)
        set_fn(i, 6, val)

    # Alignment patterns
    for ar in align:
        for ac in align:
            if reserved[ar][ac]:
                continue
            for dr in range(-2, 3):
                for dc in range(-2, 3):
                    border = abs(dr) == 2 or abs(dc) == 2
                    center = (dr == 0 and dc == 0)
                    set_fn(ar + dr, ac + dc, 1 if (border or center) else 0)

    # Reserve format info & dark module
    for i in range(9):
        reserved[8][i] = True
        reserved[i][8] = True
    for i in range(8):
        reserved[8][size - 1 - i] = True
        reserved[size - 1 - i][8] = True
    set_fn(size - 8, 8, 1)

    # Place data bits in zig-zag order
    bit_idx = 0
    upward = True
    c = size - 1
    while c > 0:
        if c == 6:
            c -= 1
        rows = range(size - 1, -1, -1) if upward else range(size)
        for r in rows:
            for dc in (0, -1):
                cc = c + dc
                if not reserved[r][cc]:
                    if bit_idx < len(bitstream):
                        base[r][cc] = bitstream[bit_idx]
                        bit_idx += 1
                    else:
                        base[r][cc] = 0
        upward = not upward
        c -= 2

    best_mat = None
    best_score = None
    for mask_id in range(8):
        cand = [row[:] for row in base]
        for r in range(size):
            for cc in range(size):
                if not reserved[r][cc] and _mask_bit(mask_id, r, cc):
                    cand[r][cc] ^= 1
        _place_format(cand, _format_bits(mask_id))
        sc = _penalty(cand)
        if best_score is None or sc < best_score:
            best_score = sc
            best_mat = cand

    q = max(0, int(quiet))
    if q == 0:
        return best_mat
    full = size + 2 * q
    padded = [[0] * full for _ in range(full)]
    for r in range(size):
        padded[r + q][q:q + size] = best_mat[r]
    return padded


def qr_svg(text, size_px=280):
    """Vektor SVG QR kodi (4 modulli oq hoshiya bilan)."""
    mat = qr_matrix(text, quiet=4)
    n = len(mat)
    rects = []
    for r in range(n):
        row = mat[r]
        c = 0
        while c < n:
            if row[c]:
                start = c
                while c < n and row[c]:
                    c += 1
                rects.append('<rect x="%d" y="%d" width="%d" height="1"/>' % (start, r, c - start))
            else:
                c += 1
    return (
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" '
        'width="%d" height="%d" shape-rendering="crispEdges">'
        '<rect width="%d" height="%d" fill="#fff"/>'
        '<g fill="#000">%s</g></svg>'
        % (n, n, int(size_px), int(size_px), n, n, "".join(rects))
    )


def qr_png_bytes(text, size_px=420, label=None):
    """PNG formatidagi QR kod rasmi (ixtiyoriy ostki yozuv bilan)."""
    if cv2 is None:
        raise RuntimeError("OpenCV o'rnatilmagan")
    mat = qr_matrix(text, quiet=4)
    px = max(160, min(1200, int(size_px)))
    arr = np.where(np.asarray(mat, dtype=np.uint8) == 1, 0, 255).astype(np.uint8)
    scaled = cv2.resize(arr, (px, px), interpolation=cv2.INTER_NEAREST)
    img = cv2.cvtColor(scaled, cv2.COLOR_GRAY2BGR)
    cap = str(label or "").strip()
    if cap:
        safe_cap = cap.encode("ascii", "ignore").decode("ascii").strip() or str(text).encode("ascii", "ignore").decode("ascii").strip()
        safe_cap = safe_cap[:36]
        if safe_cap:
            strip_h = 48
            canvas = np.full((px + strip_h, px, 3), 255, dtype=np.uint8)
            canvas[:px, :] = img
            scale = 0.72 if px >= 360 else 0.55
            thick = 2 if px >= 360 else 1
            (tw, th), _ = cv2.getTextSize(safe_cap, cv2.FONT_HERSHEY_SIMPLEX, scale, thick)
            tx = max(6, (px - tw) // 2)
            ty = px + (strip_h + th) // 2 - 2
            cv2.putText(canvas, safe_cap, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, scale, (15, 23, 42), thick, cv2.LINE_AA)
            img = canvas
    ok, enc = cv2.imencode(".png", img)
    if not ok:
        raise RuntimeError("PNG kodlashda xatolik")
    return enc.tobytes()


def render_printable_sheet(stations, qr_size_cm=14.0):
    """A4 chop etishga tayyor HTML QR plakat sahifasi."""
    cm = max(6.0, min(20.0, float(qr_size_cm)))
    cards = []
    for st in stations:
        sid = html.escape(str(st.get("id", "")))
        name = html.escape(str(st.get("name", sid)))
        payload = str(st.get("qr", sid))
        dwell = st.get("dwell", 8)
        svg = qr_svg(payload, size_px=320)
        cards.append(
            '<article class="card">'
            '<div class="station-title">%s</div>'
            '<div class="qr-wrap" style="width:%.1fcm;height:%.1fcm">%s</div>'
            '<div class="payload">QR: <strong>%s</strong> · ID: %s</div>'
            '<div class="hint">Kutish: %ss · Kesish chizig‘i bo‘ylab qirqing va %.0f sm balandlikda devorga yopishtiring</div>'
            '</article>'
            % (name, cm, cm, svg, html.escape(payload), sid, html.escape(str(dwell)), 45)
        )
    return """<!DOCTYPE html>
<html lang="uz">
<head>
<meta charset="utf-8">
<title>Bekat QR Kodlari — Chop Etish (A4)</title>
<style>
  @page { size: A4 portrait; margin: 12mm; }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: "Segoe UI", Arial, sans-serif; background: #f1f5f9; color: #0f172a; }
  .toolbar {
    display: flex; align-items: center; justify-content: space-between; gap: 12px;
    padding: 12px 20px; background: #0f172a; color: #fff;
  }
  .toolbar button, .toolbar a {
    background: #22c55e; color: #052e16; border: 0; border-radius: 8px;
    padding: 8px 14px; font-weight: 700; text-decoration: none; cursor: pointer; font-size: 14px;
  }
  .toolbar a { background: #334155; color: #fff; }
  .sheet {
    display: flex; flex-wrap: wrap; gap: 14px; justify-content: center;
    padding: 18px;
  }
  .card {
    background: #fff; border: 2px dashed #475569; border-radius: 10px;
    padding: 16px 18px; text-align: center;
    page-break-inside: avoid; break-inside: avoid;
    display: flex; flex-direction: column; align-items: center; gap: 10px;
  }
  .station-title { font-size: 24px; font-weight: 800; letter-spacing: 0.5px; }
  .qr-wrap svg { width: 100%%; height: 100%%; display: block; }
  .payload { font-size: 15px; font-family: Consolas, monospace; color: #1e293b; }
  .hint { font-size: 11px; color: #475569; max-width: 14cm; }
  @media print {
    body { background: #fff; }
    .toolbar { display: none; }
    .sheet { padding: 0; gap: 8mm; }
    .card { border: 1.5pt dashed #000; page-break-after: auto; }
  }
</style>
</head>
<body>
  <div class="toolbar">
    <div><strong>Pi 4 Robot — Bekat QR Kodlari</strong> (O‘lcham: %.1f × %.1f sm, ECC M)</div>
    <div style="display:flex;gap:8px">
      <a href="/">← Panelga qaytish</a>
      <button onclick="window.print()">Chop etish (Print)</button>
    </div>
  </div>
  <main class="sheet">%s</main>
</body>
</html>""" % (cm, cm, "".join(cards))


# ------------------------------------------------------------------ StationStore
DEFAULT_STATIONS = (
    {"id": "BAZA", "name": "Baza (Start)", "qr": "BAZA", "dwell": 0},
    {"id": "BEKAT_A", "name": "Bekat A", "qr": "BEKAT_A", "dwell": 8},
    {"id": "BEKAT_B", "name": "Bekat B", "qr": "BEKAT_B", "dwell": 8},
    {"id": "BEKAT_C", "name": "Bekat C", "qr": "BEKAT_C", "dwell": 8},
)

_PREFIX_RE = re.compile(r"^(?:station|bekat|stop|point)\s*[:=\-]\s*", re.IGNORECASE)


def normalize_qr_text(text):
    """Bo'shliq va ixtiyoriy prefikslarni olib tashlab katta harfga keltiradi."""
    s = str(text or "").strip()
    s = _PREFIX_RE.sub("", s).strip()
    return s.upper()


def _sanitize_id(raw):
    s = re.sub(r"[^A-Za-z0-9_\-]+", "_", str(raw or "").strip().upper()).strip("_")
    if not s:
        raise ValueError("Bekat ID bo'sh bo'lishi mumkin emas")
    return s[:24]


class StationStore:
    """stations.json faylida saqlanadigan bekatlar ro'yxati."""

    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self._items = []
        self._load()

    def _load(self):
        loaded = None
        if self.path and os.path.exists(self.path):
            try:
                with open(self.path, encoding="utf-8") as f:
                    data = json.load(f)
                if isinstance(data, list) and data:
                    loaded = [self._clean(item) for item in data if isinstance(item, dict)]
            except (OSError, ValueError, TypeError):
                loaded = None
        with self.lock:
            self._items = loaded if loaded else [dict(x) for x in DEFAULT_STATIONS]
        if loaded is None and self.path:
            self._save()

    def _clean(self, item):
        sid = _sanitize_id(item.get("id") or item.get("name"))
        name = str(item.get("name") or sid).strip()[:40]
        qr = str(item.get("qr") or sid).strip()[:60]
        if not qr:
            qr = sid
        # Verify QR fits v1..v4
        _pick_spec(qr.encode("utf-8"))
        dwell = max(0.0, min(120.0, float(item.get("dwell", 8))))
        return {"id": sid, "name": name, "qr": qr, "dwell": round(dwell, 1)}

    def _save(self):
        if not self.path:
            return
        with self.lock:
            payload = list(self._items)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
        os.replace(tmp, self.path)

    def list(self):
        with self.lock:
            return [dict(x) for x in self._items]

    def get(self, sid):
        key = normalize_qr_text(sid)
        with self.lock:
            for item in self._items:
                if item["id"].upper() == key:
                    return dict(item)
        return None

    def upsert(self, sid, name, qr=None, dwell=8):
        rec = self._clean({"id": sid, "name": name, "qr": qr or sid, "dwell": dwell})
        with self.lock:
            for i, item in enumerate(self._items):
                if item["id"] == rec["id"]:
                    self._items[i] = rec
                    break
            else:
                self._items.append(rec)
        self._save()
        return dict(rec)

    def delete(self, sid):
        key = normalize_qr_text(sid)
        with self.lock:
            before = len(self._items)
            self._items = [x for x in self._items if x["id"].upper() != key]
            changed = len(self._items) != before
        if changed:
            self._save()
        return changed

    def reset_defaults(self):
        with self.lock:
            self._items = [dict(x) for x in DEFAULT_STATIONS]
        self._save()
        return self.list()

    def match(self, raw_text):
        key = normalize_qr_text(raw_text)
        if not key:
            return None
        with self.lock:
            for item in self._items:
                if (
                    normalize_qr_text(item.get("qr")) == key
                    or normalize_qr_text(item.get("id")) == key
                    or normalize_qr_text(item.get("name")) == key
                ):
                    return dict(item)
        return None


# ------------------------------------------------------------------ QrStationDetector
class QrStationDetector:
    """4K USB kamera (asosiy) va HP60C RGB (zaxira) dan QR kodlarni aniqlaydi."""

    HOLD = 1.6
    CAM4K_MAX_W = 800
    CAM4K_FX_RATIO = 0.85

    def __init__(self, cam4k, depth_cam, store, active_fn, qr_size_m=0.14, fps=4.0):
        self.cam4k = cam4k
        self.depth_cam = depth_cam
        self.store = store
        self.active_fn = active_fn
        self.qr_size_m = max(0.06, min(0.40, float(qr_size_m)))
        self.period = 1.0 / max(1.0, float(fps))

        self.running = False
        self._thread = None
        self._lock = threading.Lock()
        self._seen = {}
        self._last_4k_seq = -1
        self._last_hp_seq = -1
        self._tick = 0

        self._det_aruco = None
        self._det_std = None
        if cv2 is not None:
            if hasattr(cv2, "QRCodeDetectorAruco"):
                try:
                    self._det_aruco = cv2.QRCodeDetectorAruco()
                except Exception:
                    self._det_aruco = None
            if hasattr(cv2, "QRCodeDetector"):
                try:
                    self._det_std = cv2.QRCodeDetector()
                except Exception:
                    self._det_std = None

    def set_qr_size(self, cm):
        val = max(6.0, min(40.0, float(cm)))
        with self._lock:
            self.qr_size_m = val / 100.0
        return val

    def start(self):
        if cv2 is None or (self._det_aruco is None and self._det_std is None):
            return
        self.running = True
        self._thread = threading.Thread(target=self._loop, name="qr-detector", daemon=True)
        self._thread.start()

    def stop(self):
        self.running = False
        if self._thread:
            self._thread.join(2.0)

    def _decode_multi(self, img, allow_std_fallback=False):
        """Returns list of (text, pts_4x2_float). Fast Aruco path first (~10-15 ms on Pi 4)."""
        if img is None or img.size == 0:
            return []
        if self._det_aruco is not None:
            try:
                ok, texts, points, _ = self._det_aruco.detectAndDecodeMulti(img)
                if ok and texts is not None and points is not None:
                    res = []
                    for txt, pts in zip(texts, points):
                        txt = (txt or "").strip()
                        if txt and pts is not None:
                            res.append((txt, np.asarray(pts, dtype=np.float32).reshape(4, 2)))
                    if res:
                        return res
            except Exception:
                try:
                    txt, pts, _ = self._det_aruco.detectAndDecode(img)
                    txt = (txt or "").strip()
                    if txt and pts is not None:
                        return [(txt, np.asarray(pts, dtype=np.float32).reshape(4, 2))]
                except Exception:
                    pass

        if self._det_std is not None and (self._det_aruco is None or allow_std_fallback):
            small = img
            scale_back = 1.0
            ih, iw = img.shape[:2]
            if iw > 640:
                nh = max(2, int(round(ih * (640.0 / float(iw)))))
                small = cv2.resize(img, (640, nh), interpolation=cv2.INTER_AREA)
                scale_back = float(iw) / 640.0
            try:
                ok, texts, points, _ = self._det_std.detectAndDecodeMulti(small)
                if ok and texts is not None and points is not None:
                    res = []
                    for txt, pts in zip(texts, points):
                        txt = (txt or "").strip()
                        if txt and pts is not None:
                            arr = np.asarray(pts, dtype=np.float32).reshape(4, 2) * scale_back
                            res.append((txt, arr))
                    if res:
                        return res
            except Exception:
                pass
        return []

    def _build_entry(self, text, pts, fw, fh, f_px, source, use_depth=False):
        pts = np.asarray(pts, dtype=np.float32).reshape(4, 2)
        side_px = float(np.mean([np.hypot(*(pts[k] - pts[(k + 1) % 4])) for k in range(4)]))
        if side_px < 8.0:
            return None
        with self._lock:
            qr_size_m = self.qr_size_m
        dist_pnp = max(0.15, min(6.0, (f_px * qr_size_m) / side_px))
        u_c = float(np.mean(pts[:, 0])) / max(1.0, float(fw))
        v_c = float(np.mean(pts[:, 1])) / max(1.0, float(fh))
        dist = dist_pnp
        if use_depth and self.depth_cam is not None:
            try:
                pr = self.depth_cam.probe(u_c, v_c)
                if pr.get("valid"):
                    d3 = float(pr.get("dist", dist_pnp))
                    if 0.25 <= d3 <= 3.8:
                        dist = 0.65 * d3 + 0.35 * dist_pnp
            except Exception:
                pass
        box = [[round(max(0.0, min(1.0, float(x) / fw)), 4),
                round(max(0.0, min(1.0, float(y) / fh)), 4)]
               for x, y in pts]
        st = self.store.match(text) if self.store is not None else None
        return {
            "text": text,
            "norm": normalize_qr_text(text),
            "station_id": st["id"] if st else None,
            "station_name": st["name"] if st else None,
            "dist": round(float(dist), 2),
            "cx": round((u_c - 0.5) * 2.0, 3),
            "cy": round(v_c, 3),
            "box": box,
            "source": source,
            "side_px": round(side_px, 1),
        }

    def _scan_cam4k(self, allow_std_fallback=False):
        if self.cam4k is None or not self.cam4k.ok:
            return []
        raw, seq = self.cam4k.raw_jpeg() if hasattr(self.cam4k, "raw_jpeg") else (None, -1)
        if raw is None or seq == self._last_4k_seq:
            return []
        self._last_4k_seq = seq
        img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return []
        ih, iw = img.shape[:2]
        if iw > self.CAM4K_MAX_W:
            nh = max(2, int(round(ih * (self.CAM4K_MAX_W / float(iw)))))
            img = cv2.resize(img, (self.CAM4K_MAX_W, nh), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        fh, fw = gray.shape[:2]
        f_px = self.CAM4K_FX_RATIO * fw
        out = []
        for txt, pts in self._decode_multi(gray, allow_std_fallback=allow_std_fallback):
            ent = self._build_entry(txt, pts, fw, fh, f_px, "cam4k", use_depth=False)
            if ent is not None:
                out.append(ent)
        return out

    def _scan_hp60c(self):
        if self.depth_cam is None or not self.depth_cam.ok:
            return []
        if self.depth_cam.seq == self._last_hp_seq:
            return []
        bgr, seq = self.depth_cam.color(reduced=False)
        if bgr is None:
            return []
        self._last_hp_seq = seq
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        fh, fw = gray.shape[:2]
        f_px = float(getattr(self.depth_cam, "color_fx", 590.0)) * (fw / 640.0)
        out = []
        for txt, pts in self._decode_multi(gray, allow_std_fallback=False):
            ent = self._build_entry(txt, pts, fw, fh, f_px, "hp60c", use_depth=True)
            if ent is not None:
                out.append(ent)
        return out

    def _loop(self):
        while self.running:
            t0 = time.time()
            try:
                if self.active_fn():
                    self._tick += 1
                    cam4k_ok = self.cam4k is not None and self.cam4k.ok
                    found = self._scan_cam4k(allow_std_fallback=(self._tick % 15 == 0)) if cam4k_ok else []
                    if (not cam4k_ok) or (not found and self._tick % 3 == 0):
                        found_hp = self._scan_hp60c()
                        if found_hp:
                            have = {e["norm"] for e in found}
                            for e in found_hp:
                                if e["norm"] not in have:
                                    found.append(e)
                    if found:
                        now = time.time()
                        with self._lock:
                            for e in found:
                                self._seen[e["norm"]] = (now, e)
            except Exception:
                pass
            dt = time.time() - t0
            time.sleep(max(0.03, self.period - dt))

    def current(self):
        now = time.time()
        with self._lock:
            self._seen = {k: v for k, v in self._seen.items() if now - v[0] <= self.HOLD}
            out = [dict(e, age=round(now - t, 2)) for t, e in self._seen.values()]
        out.sort(key=lambda m: (m["dist"], m["age"]))
        return out
