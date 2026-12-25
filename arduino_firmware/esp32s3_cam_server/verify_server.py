import json
import os
import socket
import sys
import time
import urllib.request
import serial

PORT = "COM25"
BAUD = 115200
TIMEOUT_S = 25.0
OUT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_JPG = os.path.join(OUT_DIR, "live_capture.jpg")

FRAMESIZE_VGA  = 10  # 640x480
FRAMESIZE_SVGA = 11  # 800x600
FRAMESIZE_HD   = 13  # 1280x720


def wait_for_server() -> tuple[str | None, str | None, bool]:
    print(f"Opening {PORT} at {BAUD} baud...")
    ser = serial.Serial(PORT, BAUD, timeout=0.5)
    wifi_mode = None
    wifi_ip = None
    ready = False

    try:
        ser.dtr = False
        ser.rts = True
        time.sleep(0.1)
        ser.rts = False
        ser.reset_input_buffer()

        t0 = time.time()
        while time.time() - t0 < TIMEOUT_S:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            print(line)
            if line.startswith("WIFI_MODE:"):
                wifi_mode = line.split(":", 1)[1].strip()
            elif line.startswith("WIFI_IP:"):
                wifi_ip = line.split(":", 1)[1].strip()
            elif line == "===SERVER_READY===":
                ready = True
                break
    finally:
        ser.close()

    return wifi_mode, wifi_ip, ready


def set_control(ip: str, var: str, val: int) -> None:
    url = f"http://{ip}/control?var={var}&val={val}"
    with urllib.request.urlopen(url, timeout=5) as resp:
        resp.read()


def get_status(ip: str) -> dict:
    with urllib.request.urlopen(f"http://{ip}/status", timeout=6) as resp:
        return json.loads(resp.read().decode("utf-8"))


def bench_stream(ip: str, duration_s: float, label: str) -> dict:
    sock = socket.create_connection((ip, 81), timeout=5)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.settimeout(5.0)
    sock.sendall(
        f"GET /stream HTTP/1.1\r\nHost: {ip}:81\r\nConnection: close\r\n\r\n".encode("ascii")
    )

    buf = bytearray()
    header_parsed = False
    frames = 0
    total_jpg_bytes = 0
    t_start = time.time()

    try:
        while (time.time() - t_start) < duration_s:
            chunk = sock.recv(65536)
            if not chunk:
                break
            buf.extend(chunk)

            if not header_parsed:
                idx = buf.find(b"\r\n\r\n")
                if idx < 0:
                    continue
                hdr_text = buf[:idx].decode("iso-8859-1", errors="replace")
                if "multipart/x-mixed-replace" not in hdr_text.lower():
                    raise RuntimeError(f"Unexpected HTTP headers: {hdr_text!r}")
                del buf[: idx + 4]
                header_parsed = True
                t_start = time.time()

            while True:
                soi = buf.find(b"\xff\xd8")
                if soi < 0:
                    if len(buf) > 16:
                        del buf[:-2]
                    break
                eoi = buf.find(b"\xff\xd9", soi + 2)
                if eoi < 0:
                    if soi > 0:
                        del buf[:soi]
                    break
                jpg_len = (eoi + 2) - soi
                del buf[: eoi + 2]
                frames += 1
                total_jpg_bytes += jpg_len
    finally:
        sock.close()

    elapsed = max(0.001, time.time() - t_start)
    fps = frames / elapsed
    avg_kb = (total_jpg_bytes / frames / 1024.0) if frames > 0 else 0.0
    mbps = (total_jpg_bytes * 8.0 / elapsed) / 1_000_000.0
    st = get_status(ip)
    print(f"BENCH_{label}: frames={frames} elapsed={elapsed:.2f}s client_fps={fps:.2f} "
          f"esp_fps={st.get('fps', 0):.2f} capture_ms={st.get('capture_ms', 0):.2f} "
          f"tx_ms={st.get('tx_ms', 0):.2f} avg_kb={avg_kb:.1f} throughput={mbps:.2f} Mbps "
          f"rssi={st.get('rssi', 0)} dBm")
    return {
        "frames": frames,
        "fps": fps,
        "esp_fps": st.get("fps", 0.0),
        "capture_ms": st.get("capture_ms", 0.0),
        "tx_ms": st.get("tx_ms", 0.0),
        "avg_kb": avg_kb,
        "mbps": mbps,
    }


def verify_all(ip: str) -> bool:
    ok = True

    # 1. Web UI
    with urllib.request.urlopen(f"http://{ip}/", timeout=6) as resp:
        body = resp.read()
        print(f"HTTP_INDEX: status={resp.status} bytes={len(body)} content_type={resp.headers.get('Content-Type','')}")
        if resp.status != 200 or len(body) < 1000:
            ok = False

    # 2. Initial status JSON
    st = get_status(ip)
    print(f"HTTP_STATUS: {json.dumps(st)}")
    if st.get("sensor") != "OV3660":
        ok = False

    # 3. Default HD capture
    with urllib.request.urlopen(f"http://{ip}/capture", timeout=8) as resp:
        jpg = resp.read()
        soi = len(jpg) >= 2 and jpg[0] == 0xFF and jpg[1] == 0xD8
        eoi = len(jpg) >= 2 and jpg[-2] == 0xFF and jpg[-1] == 0xD9
        print(f"HTTP_CAPTURE_HD: status={resp.status} bytes={len(jpg)} SOI={'OK' if soi else 'BAD'} EOI={'OK' if eoi else 'BAD'}")
        if resp.status == 200 and soi and eoi:
            with open(OUT_JPG, "wb") as f:
                f.write(jpg)
            print(f"SAVED_CAPTURE: {OUT_JPG}")
            try:
                from PIL import Image, ImageStat
                with Image.open(OUT_JPG) as img:
                    stat = ImageStat.Stat(img.convert("L"))
                    print(f"CAPTURE_PIL: size={img.width}x{img.height} mode={img.mode} "
                          f"mean_luma={stat.mean[0]:.2f} std_luma={stat.stddev[0]:.2f}")
            except Exception:
                pass
        else:
            ok = False

    # 4. Benchmark HD 1280x720 live stream
    hd_res = bench_stream(ip, 3.0, "HD_1280x720")
    if hd_res["frames"] < 3:
        ok = False

    # 5. Benchmark SVGA 800x600 live stream
    time.sleep(0.3)
    set_control(ip, "framesize", FRAMESIZE_SVGA)
    time.sleep(0.3)
    svga_res = bench_stream(ip, 2.5, "SVGA_800x600")
    if svga_res["frames"] < 3:
        ok = False

    # 6. Benchmark VGA 640x480 live stream
    time.sleep(0.3)
    set_control(ip, "framesize", FRAMESIZE_VGA)
    time.sleep(0.3)
    vga_res = bench_stream(ip, 2.5, "VGA_640x480")
    if vga_res["frames"] < 3:
        ok = False

    # Restore default HD 1280x720 and quality=12
    set_control(ip, "framesize", FRAMESIZE_HD)
    set_control(ip, "quality", 12)
    time.sleep(0.2)
    st2 = get_status(ip)
    print(f"RESTORED: framesize={st2.get('framesize')} quality={st2.get('quality')}")

    return ok


def main() -> int:
    wifi_mode, wifi_ip, ready = wait_for_server()
    if not ready:
        print("RESULT: FAIL (server did not reach ===SERVER_READY===)")
        return 1

    print(f"SUMMARY: mode={wifi_mode} ip={wifi_ip}")
    if wifi_mode == "STA" and wifi_ip:
        try:
            http_ok = verify_all(wifi_ip)
        except Exception as exc:
            print(f"VERIFY_ERROR: {exc}")
            return 2
        print(f"RESULT: {'PASS' if http_ok else 'HTTP_FAIL'}")
        return 0 if http_ok else 2

    if wifi_mode == "AP_FALLBACK":
        print("RESULT: AP_FALLBACK")
        return 3

    return 1


if __name__ == "__main__":
    sys.exit(main())
