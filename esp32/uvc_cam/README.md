# ESP32-S3-CAM → USB webcam (UVC) firmware

Turns each ESP32-S3-CAM board into a plain USB webcam for the Raspberry Pi 5. On the Pi it appears as
`/dev/videoN` (MJPEG, 640×480 requested by the robot software), named by port as `/dev/cam-front` /
`/dev/cam-wrist` by [`scripts/setup/setup_cameras.sh`](../../scripts/setup/setup_cameras.sh).
Decisions and wiring: [`docs/HARDWARE_BUILD.md`](../../docs/HARDWARE_BUILD.md) §6 and §12.

Built on Espressif's `usb_webcam` example (esp-iot-solution, Apache-2.0) with the
`espressif/usb_device_uvc` and `espressif/esp32-camera` components.

## What it does

- At boot it tries the known camera pin maps (Freenove/GOOUUU = ESP32-S3-EYE map first, then Seeed XIAO
  ESP32S3 Sense) and keeps the first one whose sensor answers. OV2640, OV3660 and OV5640 are detected
  automatically.
- Streams MJPEG at 800×600, **640×480**, 480×320 or 320×240, whichever the host asks for.
- Frame buffers in PSRAM (2 buffers); falls back to one internal-RAM buffer if PSRAM is missing.
- Logs to the UART ("COM") port at 115200 baud: pin map found, sensor name, stream opened/closed, and a
  health line every 10 s.

## Robot boards

| Role | Original plan (D18) | Now (D49, 2026-12-22) |
|---|---|---|
| Front camera | GOOUUU ESP32-S3-CAM V1.5 (OV5640) | Unchanged |
| Wrist camera | Second GOOUUU ESP32-S3-CAM V1.5 (OV5640) | **Substituted with the small Heemol ESP32-S3-CAM**, marked `ESP32CAM_V1.2 (303ESPCAM01)` |
| Spare | Heemol ESP32-S3-CAM | Second GOOUUU ESP32-S3-CAM V1.5 |

D18 ruled the Heemol board out because native USB is missing from its header pins. The board has its own USB-C
socket marked **USB OTG**, though, and it streamed 640×480 with this firmware on 2026-12-22.

The antenna is not needed: this firmware does not use Wi-Fi.

## The USB-C ports

The GOOUUU boards have two:

| Port | Chip | Use |
|---|---|---|
| **COM** / UART (CH343/CH340) | USB-serial bridge | Flashing and the log |
| **USB** / OTG (native GPIO19/20) | ESP32-S3 USB | The webcam - **this one goes to the Pi** |

The small Heemol board has only one, **USB OTG** (native USB). It goes to the Pi, and there is no USB-serial chip:
the log comes out of the `U0T` header pin (115200 baud, needs a 3.3 V USB-serial adapter).

## Build

Needs ESP-IDF 5.1 or newer. Either with Docker (no local install):

```bash
docker run --rm -v "$PWD/esp32/uvc_cam":/project -w /project espressif/idf:v5.4.2 idf.py set-target esp32s3 build
```

or with a local ESP-IDF:

```bash
cd esp32/uvc_cam && idf.py set-target esp32s3 && idf.py build
```

The first build downloads the two components from the ESP Component Registry into `managed_components/`.

## Flash

**GOOUUU:** connect the **COM** port. If the board does not enter download mode by itself, hold **BOOT**, tap **RST**,
release **BOOT**.

```bash
cd esp32/uvc_cam && idf.py -p /dev/cu.usbserial-XXXX flash monitor
```

**Heemol (small board):** connect its **USB OTG** port. With its factory firmware it shows up as
`/dev/cu.usbmodemXXXX` and can be flashed directly. Once this webcam firmware is running that serial port is gone,
and the board has an **RST** button but no visible BOOT button. To flash it again, connect header pin `IO0` to `GND`,
tap **RST**, remove the connection, then flash (standard ESP32-S3 download mode, not yet tried on this board).

Without ESP-IDF, `esptool.py` with the files in `build/` works too
(`build/flash_args` lists the offsets: bootloader `0x0`, partition table `0x8000`, app `0x10000`).

Expected log:

```
I fef_cam: trying pin map: Freenove/GOOUUU ESP32-S3-CAM (ESP32-S3-EYE map)
I fef_cam: camera found: OV5640 on "Freenove/GOOUUU ESP32-S3-CAM (ESP32-S3-EYE map)"
I fef_cam: USB webcam ready - connect the native USB port to the Pi
```

## Check on the Pi

```bash
lsusb | grep -i 303a                 # "FEF4SD Camera"
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
ffplay -f v4l2 -input_format mjpeg -video_size 640x480 /dev/video0     # or the dashboard
```

## Settings (`idf.py menuconfig` → "FEF-AI 4SD camera")

| Option | Default | When to change |
|---|---|---|
| Camera pin map | Auto-detect | Pick the board's map once known, or enter a custom map if none answers |
| JPEG quality | 12 | Raise the number if the log reports dropped oversized frames |
| Flip vertically / Mirror | off | Match how the camera is mounted (front / wrist) |
| XCLK | 20 MHz | Lower to 10-16 MHz if the image shows stripes or the stream drops |

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `no camera answered on any pin map` | Ribbon cable not seated (contacts towards the board, latch closed), or a board with a different pin map: find its schematic and set a custom map |
| Pi sees no new device | Cable on the COM port instead of USB/OTG, or a charge-only cable |
| Stream stalls / `frame ... dropped` | JPEG too large: raise the quality number, or use 640×480 |
| Image upside down | Enable *Flip vertically* |
