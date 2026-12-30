import argparse
from pathlib import Path
import struct
import sys
import threading
import time

MAGIC = b"\xaa\x55\xca\xfe"
FOOTER = b"\x55\xaa\xef\xbe"
JPEG_SOI = b"\xff\xd8"
MAX_FRAME_BYTES = 524_288  # 512 KB ceiling for HD/UXGA JPEG frames
WINDOW_NAME = "ESP32-S3 CAM (UART)"


def extract_frames(buf: bytearray) -> tuple[list[bytes], int]:
    """Extract all complete framed JPEG payloads from a rolling serial buffer."""
    frames: list[bytes] = []
    dropped = 0

    while True:
        idx = buf.find(MAGIC)
        if idx < 0:
            # Keep last 3 bytes in case MAGIC is split across two serial reads.
            if len(buf) > 3:
                del buf[:-3]
            break

        if idx > 0:
            del buf[:idx]

        if len(buf) < 10:
            break

        frame_len = struct.unpack_from("<I", buf, 4)[0]
        if frame_len < 2 or frame_len > MAX_FRAME_BYTES or buf[8:10] != JPEG_SOI:
            dropped += 1
            del buf[:4]
            continue

        total_len = 8 + frame_len + 4
        if len(buf) < total_len:
            break

        if buf[8 + frame_len : total_len] != FOOTER:
            dropped += 1
            del buf[:4]
            continue

        frames.append(bytes(buf[8 : 8 + frame_len]))
        del buf[:total_len]

    return frames, dropped


class FrameMailbox:
    """Single-slot latest-frame handoff so GUI rendering never stalls serial RX."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._event = threading.Event()
        self._latest: bytes | None = None
        self.dropped = 0
        self.init_err: str | None = None
        self.reader_err: str | None = None

    def push(self, jpeg: bytes, dropped: int = 0) -> None:
        with self._lock:
            self._latest = jpeg
            self.dropped += dropped
        self._event.set()

    def note_dropped(self, dropped: int) -> None:
        if dropped:
            with self._lock:
                self.dropped += dropped

    def pop(self, timeout: float = 0.05) -> bytes | None:
        if not self._event.wait(timeout):
            return None
        with self._lock:
            self._event.clear()
            raw = self._latest
            self._latest = None
            return raw


def pick_serial_port(explicit_port: str | None) -> str:
    """Return explicit COM port or auto-select the connected USB-UART adapter."""
    if explicit_port:
        return explicit_port

    from serial.tools import list_ports

    ports = list(list_ports.comports())
    usb_ports = [
        p for p in ports
        if p.vid is not None or "USB" in (p.hwid or "").upper()
    ]
    if len(usb_ports) == 1:
        return usb_ports[0].device
    if len(usb_ports) > 1:
        for p in usb_ports:
            if p.vid in (0x1A86, 0x10C4, 0x0403):
                return p.device
        return usb_ports[0].device

    avail = ", ".join(p.device for p in ports) or "none"
    raise RuntimeError(f"No USB-UART port detected (available: {avail}). Pass --port COMx.")


def _serial_reader(ser, mailbox: FrameMailbox, stop_event: threading.Event) -> None:
    buf = bytearray()
    try:
        while not stop_event.is_set():
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                continue
            buf.extend(chunk)
            if mailbox.init_err is None and b"CAM_INIT_ERR:" in buf:
                idx = buf.find(b"CAM_INIT_ERR:")
                line = buf[idx : idx + 32].split(b"\n", 1)[0].decode("ascii", errors="replace")
                mailbox.init_err = line.strip()

            frames, dropped = extract_frames(buf)
            if frames:
                mailbox.push(frames[-1], dropped)
            else:
                mailbox.note_dropped(dropped)
    except Exception as exc:
        if not stop_event.is_set():
            mailbox.reader_err = str(exc)


def run_viewer(port: str | None, baud: int) -> int:
    try:
        import cv2
        import numpy as np
        import serial
    except ImportError as exc:
        print(
            f"Missing dependency: {exc}. Run: python -m pip install opencv-python pyserial",
            file=sys.stderr,
        )
        return 1

    try:
        target_port = pick_serial_port(port)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1

    ser = serial.Serial()
    ser.port = target_port
    ser.baudrate = baud
    ser.timeout = 0.05
    ser.rtscts = False
    ser.dsrdtr = False
    # Set DTR/RTS low before open() so CH343 does not reset ESP32-S3 into download mode.
    ser.dtr = False
    ser.rts = False

    try:
        ser.open()
        if hasattr(ser, "set_buffer_size"):
            ser.set_buffer_size(rx_size=131072)
    except serial.SerialException as exc:
        print(
            f"Failed to open {target_port}: {exc}\n"
            "Close Arduino IDE Serial Monitor if the port is busy.",
            file=sys.stderr,
        )
        return 1

    print(f"Streaming from {target_port} at {baud} baud. Press 'q' or Esc to quit, 's' to save.")
    ser.reset_input_buffer()

    mailbox = FrameMailbox()
    stop_event = threading.Event()
    reader = threading.Thread(target=_serial_reader, args=(ser, mailbox, stop_event), daemon=True)
    reader.start()

    fps = 0.0
    last_frame_ts = time.perf_counter()
    last_warn_ts = last_frame_ts
    reported_init_err = False
    reported_drop_warn = False
    window_ready = False
    frame_count = 0

    try:
        while True:
            if mailbox.init_err and not reported_init_err:
                print(
                    f"ESP32 reported {mailbox.init_err} (check camera ribbon / PSRAM / pinout).",
                    file=sys.stderr,
                )
                reported_init_err = True
            if mailbox.reader_err:
                print(f"Serial reader error: {mailbox.reader_err}", file=sys.stderr)
                break

            raw = mailbox.pop(timeout=0.05)
            if raw is not None:
                arr = np.frombuffer(raw, dtype=np.uint8)
                decoded = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if decoded is not None:
                    now = time.perf_counter()
                    dt = now - last_frame_ts
                    if dt > 0:
                        inst_fps = 1.0 / dt
                        fps = inst_fps if frame_count == 0 else (0.8 * fps + 0.2 * inst_fps)
                    last_frame_ts = now
                    last_warn_ts = now
                    frame_count += 1

                    if not window_ready:
                        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
                        window_ready = True

                    h, w = decoded.shape[:2]
                    cv2.putText(
                        decoded,
                        f"{w}x{h} | {fps:.1f} FPS | {len(raw) / 1024:.1f} KB",
                        (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (0, 255, 0),
                        2,
                    )
                    cv2.imshow(WINDOW_NAME, decoded)

                    key = cv2.waitKey(1) & 0xFF
                    if key in (ord("q"), 27):
                        break
                    if key == ord("s"):
                        out_path = Path(__file__).with_name(f"snap_{int(time.time())}.jpg")
                        cv2.imwrite(str(out_path), decoded)
                        print(f"Saved {out_path}")
                    if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                        break
                    continue

            now = time.perf_counter()
            if frame_count == 0 and now - last_warn_ts > 5.0:
                if mailbox.dropped > 5 and not reported_drop_warn:
                    print(
                        f"Framing errors on {target_port} at {baud} baud — try lowering BAUD_RATE to 2000000.",
                        file=sys.stderr,
                    )
                    reported_drop_warn = True
                else:
                    print(
                        f"Waiting for camera frames on {target_port} ({baud} baud)... "
                        "Verify sketch uploaded, baud matches, and board is not in BOOT mode.",
                        file=sys.stderr,
                    )
                last_warn_ts = now

            if window_ready:
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                    break
    finally:
        stop_event.set()
        reader.join(timeout=1.0)
        ser.close()
        cv2.destroyAllWindows()

    return 0


def _self_test() -> None:
    def make_packet(payload: bytes) -> bytes:
        return MAGIC + struct.pack("<I", len(payload)) + payload + FOOTER

    f1 = JPEG_SOI + b"\xff\xe0testframe1\xff\xd9"
    f2 = JPEG_SOI + b"\xff\xe0testframe2\xff\xd9\x00\x00"  # OV2640 DMA trailing zeros

    # 1. Leading boot noise + split packet + back-to-back second packet
    stream = bytearray(b"ESP-ROM:esp32s3\r\n" + make_packet(f1) + make_packet(f2))
    buf = bytearray()
    got: list[bytes] = []
    for i in range(0, len(stream), 7):
        buf.extend(stream[i : i + 7])
        frames, dropped = extract_frames(buf)
        assert dropped == 0, f"Unexpected drop: {dropped}"
        got.extend(frames)
    assert got == [f1, f2], f"Expected {[f1, f2]}, got {got}"
    assert len(buf) == 0, f"Buffer should be empty, got {len(buf)}"

    # 2. Fake MAGIC in noise + dropped byte mid-packet followed by valid packet
    bad_no_soi = MAGIC + struct.pack("<I", 50000) + b"NOT_JPEG_DATA"
    corrupt_footer = MAGIC + struct.pack("<I", len(f1)) + f1 + b"\x00\x00\x00\x00"
    buf = bytearray(bad_no_soi + corrupt_footer + make_packet(f2))
    frames, dropped = extract_frames(buf)
    assert frames == [f2], f"Expected recovery to {[f2]}, got {frames}"
    assert dropped == 2, f"Expected 2 drops, got {dropped}"

    # 3. MAGIC split at buffer boundary
    pkt = make_packet(f1)
    buf = bytearray(b"junk" + pkt[:2])
    assert extract_frames(buf) == ([], 0)
    buf.extend(pkt[2:])
    assert extract_frames(buf) == ([f1], 0)

    # 4. FrameMailbox overwrites stale frames and preserves dropped count
    box = FrameMailbox()
    box.push(f1, dropped=1)
    box.push(f2, dropped=2)
    assert box.pop(timeout=0.05) == f2
    assert box.pop(timeout=0.01) is None
    assert box.dropped == 3

    print("Self-test passed: all framing, mailbox, and recovery checks OK.")


def main() -> int:
    parser = argparse.ArgumentParser(description="View ESP32-S3-CAM JPEG stream over USB-UART.")
    parser.add_argument("--port", help="COM port (auto-detects USB-UART if omitted, e.g. COM9)")
    parser.add_argument("--baud", type=int, default=2000000, help="UART baud rate (default: 2000000)")
    parser.add_argument("--self-test", action="store_true", help="Run framing parser checks and exit")
    args = parser.parse_args()

    if args.self_test:
        _self_test()
        return 0
    return run_viewer(args.port, args.baud)


if __name__ == "__main__":
    raise SystemExit(main())
