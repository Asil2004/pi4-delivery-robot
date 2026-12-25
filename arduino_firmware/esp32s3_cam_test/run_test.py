import base64
import os
import sys
import time
import serial

PORT = "COM25"
BAUD = 115200
TIMEOUT_S = 30.0
OUT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_JPG = os.path.join(OUT_DIR, "captured_frame.jpg")


def analyze_image(path: str, data: bytes) -> None:
    soi_ok = len(data) >= 2 and data[0] == 0xFF and data[1] == 0xD8
    eoi_ok = len(data) >= 2 and data[-2] == 0xFF and data[-1] == 0xD9
    print(f"JPEG_MARKERS: SOI={'OK' if soi_ok else 'BAD'} EOI={'OK' if eoi_ok else 'BAD'}")

    try:
        from PIL import Image, ImageStat
        with Image.open(path) as img:
            gray = img.convert("L")
            stat = ImageStat.Stat(gray)
            print(f"IMAGE_PIL: size={img.width}x{img.height} mode={img.mode} "
                  f"mean_luma={stat.mean[0]:.2f} std_luma={stat.stddev[0]:.2f}")
            return
    except Exception:
        pass

    try:
        import cv2
        import numpy as np
        arr = np.frombuffer(data, dtype=np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if img is not None:
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            print(f"IMAGE_CV2: size={img.shape[1]}x{img.shape[0]} channels={img.shape[2]} "
                  f"mean_luma={float(gray.mean()):.2f} std_luma={float(gray.std()):.2f}")
            return
    except Exception:
        pass

    print(f"IMAGE_RAW: bytes={len(data)} header={data[:4].hex()} footer={data[-4:].hex()}")


def main() -> int:
    print(f"Opening {PORT} at {BAUD} baud...")
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.5)
    except Exception as exc:
        print(f"ERROR: Cannot open {PORT}: {exc}")
        return 1

    try:
        # Clean normal reset via RTS (EN low then high, GPIO0 high)
        ser.dtr = False
        ser.rts = True
        time.sleep(0.1)
        ser.rts = False
        ser.reset_input_buffer()

        t0 = time.time()
        in_jpeg = False
        expected_len = None
        expected_w = None
        expected_h = None
        b64_lines = []
        cam_init_ok = False
        jpeg_done = False
        test_done = False

        while time.time() - t0 < TIMEOUT_S:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue

            if line.startswith("===JPEG_BEGIN"):
                in_jpeg = True
                b64_lines = []
                parts = line.replace("===", "").strip().split()
                if len(parts) >= 4:
                    try:
                        expected_len = int(parts[1])
                        expected_w = int(parts[2])
                        expected_h = int(parts[3])
                    except ValueError:
                        pass
                print(line)
                continue

            if line == "===JPEG_END===":
                in_jpeg = False
                jpeg_done = True
                print(line)
                continue

            if in_jpeg:
                b64_lines.append(line)
                continue

            print(line)
            if line.startswith("CAMERA_INIT: OK"):
                cam_init_ok = True
            if line == "===TEST_DONE===":
                test_done = True
                break
    finally:
        ser.close()

    if not test_done:
        print(f"WARNING: Timed out after {TIMEOUT_S:.0f}s before ===TEST_DONE===")

    if not cam_init_ok:
        print("RESULT: FAIL (camera init did not succeed)")
        return 1

    if not jpeg_done or not b64_lines:
        print("RESULT: FAIL (no JPEG frame received)")
        return 1

    b64_payload = "".join(b64_lines)
    try:
        jpg_bytes = base64.b64decode(b64_payload, validate=False)
    except Exception as exc:
        print(f"RESULT: FAIL (base64 decode error: {exc})")
        return 1

    with open(OUT_JPG, "wb") as f:
        f.write(jpg_bytes)

    size_match = (expected_len is None or len(jpg_bytes) == expected_len)
    print(f"SAVED_JPEG: {OUT_JPG}")
    print(f"JPEG_SIZE: decoded={len(jpg_bytes)} expected={expected_len} match={'YES' if size_match else 'NO'} "
          f"resolution={expected_w}x{expected_h}")
    analyze_image(OUT_JPG, jpg_bytes)

    soi_ok = len(jpg_bytes) >= 2 and jpg_bytes[0] == 0xFF and jpg_bytes[1] == 0xD8
    eoi_ok = len(jpg_bytes) >= 2 and jpg_bytes[-2] == 0xFF and jpg_bytes[-1] == 0xD9
    if size_match and soi_ok and eoi_ok:
        print("RESULT: PASS")
        return 0

    print("RESULT: FAIL (JPEG validation failed)")
    return 1


if __name__ == "__main__":
    sys.exit(main())
