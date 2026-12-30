# esp32-s3-cam-opencv

Stream live JPEG frames from an ESP32-S3-CAM over USB-UART directly into Python / OpenCV — no Wi-Fi setup needed.

I built this because streaming over USB serial is simpler and more reliable for quick bench testing than dealing with Wi-Fi APs or IP addresses.

## How it works

The ESP32-S3 wraps each JPEG frame in a simple binary packet and sends it over UART0 (`Serial0`) at `2000000` baud:

```text
[0xAA 0x55 0xCA 0xFE] + [4-byte LE length] + [JPEG bytes] + [0x55 0xAA 0xEF 0xBE]
```

On the PC side, `cam_viewer.py`:
- auto-detects the USB-UART COM port (or takes `--port`)
- pulls DTR/RTS low before opening the port so CH343 doesn't reset the board into boot mode
- reads serial data in a background thread with a latest-frame slot so OpenCV rendering never blocks incoming frames
- overlays resolution, FPS, and frame size on screen

## Hardware & settings

- Tested pinout: ESP32-S3-CAM dual-USB-C boards (ESP32S3_EYE / Freenove / Goouuu N16R8)
- PSRAM enabled: VGA (`640x480`) JPEG, 3 frame buffers, `CAMERA_GRAB_LATEST`
- No PSRAM fallback: QVGA (`320x240`) JPEG, 1 frame buffer
- Default baud: `2000000` (can be bumped to `4000000` on both sides if your USB-UART bridge stays clean)

## Setup & run

1. Open `esp32_s3_cam_serial/esp32_s3_cam_serial.ino` in Arduino IDE, enable PSRAM if your board has it, and upload.
2. Close Arduino Serial Monitor so the COM port is free.
3. Install Python dependencies and run the viewer:

```bash
pip install -r requirements.txt
python cam_viewer.py
```

Optional flags:

```bash
python cam_viewer.py --port COM9 --baud 2000000
python cam_viewer.py --self-test
```

Controls: `s` saves a snapshot (`snap_<timestamp>.jpg`), `q` or `Esc` quits.

## Files

- `esp32_s3_cam_serial/esp32_s3_cam_serial.ino` — ESP32-S3 camera firmware
- `cam_viewer.py` — OpenCV serial viewer and framing self-test
- `requirements.txt` — Python dependencies
