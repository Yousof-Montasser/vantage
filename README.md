# Vantage

**Real-time OCR that extracts aircraft & target coordinates from FLIR/HUD video and streams them live to a TAK map (ATAK/WinTAK) as CoT.**

> The position data is already on the screen — Vantage reads it and puts it on the map.

![Python](https://img.shields.io/badge/Python-3.10%2B-blue)
![License](https://img.shields.io/badge/License-MIT-green)
![Platform](https://img.shields.io/badge/Platform-macOS%20%7C%20Linux%20%7C%20Windows-lightgrey)

![Vantage demo — FLIR video on the left, live TAK map on the right](docs/demo.gif)

*Left: Vantage reads the coordinates off a FLIR HUD feed (fields boxed in green). Right: iTAK renders the aircraft and target moving live on the map.*

![Vantage interface](docs/screenshot.png)

---

## Why

Surveillance and FLIR feeds burn the important numbers — **latitude, longitude, altitude, heading, slant range** — right into the video as an on-screen overlay. But that video is often **all you have**: no telemetry data-link, no metadata, just pixels.

Vantage treats the overlay the way a human operator does — it **reads the numbers off the screen** — and turns them into a live, moving map. If you can see the feed, Vantage can map it.

## How it works

```
 video file / stream URL
          │
          ▼
   frame grab  ──►  crop fixed ROIs  ──►  PaddleOCR (recognition-only)
                                                   │
                                    coordinate_parser (DMS repair)
                                                   │
                                                   ▼
                              CoT XML  ──►  UDP multicast  ──►  ATAK / WinTAK
```

1. **Capture** — read a local video file or a network/stream URL (RTSP/RTMP/HTTP/UDP, including an OBS-published stream).
2. **OCR** — crop the fixed overlay regions (ROIs) and recognize the text with PaddleOCR.
3. **Parse** — convert the DMS coordinate strings to decimal degrees, repairing common OCR damage along the way.
4. **Stream** — build Cursor-on-Target (CoT) events for the aircraft and its camera target and broadcast them to the TAK mesh, where ATAK/WinTAK renders them live.

## Features

- 📹 **Any source** — local video files *or* stream URLs (RTSP/RTMP/HTTP/UDP; works with OBS, or skip OBS entirely for direct URLs).
- 🖥️ **Live embedded preview** with playback controls (pause / resume / −5s / +5s) that stays smooth while OCR runs.
- 🎯 **Draw-your-own ROIs** — point-and-drag a box for each field, then **save/load** the layout as JSON. Capture it once per camera sensor and reuse it.
- 🛰️ **Plane + target tracks** sent as linked CoT events to the TAK mesh.
- 🧠 **Intelligent coordinate parser** that repairs predictable OCR mistakes instead of discarding the read.
- ⚡ **Recognition-only OCR in a separate process** — fast, and the video never stutters.

## Getting started

Requires **Python 3.10+**.

```bash
# 1. clone
git clone https://github.com/Yousof-Montasser/vantage.git
cd vantage

# 2. create a virtual environment
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate

# 3. install Python dependencies
pip install -r requirements.txt

# 4. install Tkinter (NOT a pip package)
#    macOS (Homebrew):   brew install python-tk
#    Debian/Ubuntu:      sudo apt install python3-tk
#    Windows:            included with the python.org installer
```

Run the app:

```bash
python app.py
```

> A sample video is **not** included in the repo (FLIR footage is large). Use your own clip, or any FLIR/DRONE HUD video with a burned-in coordinate overlay.

## Usage

### GUI (`app.py`)

1. **Source** — Browse to a video file, or paste a stream URL.
2. **Set ROIs…** — draw a box over each field on a paused frame (drag, press **ENTER** to confirm each; **ENTER** on an empty box keeps the current one). **Save ROIs…** to reuse the layout later.
3. **TAK** — set the mesh **group** (`239.2.3.1`) and **port** (`6969`), or tick *Don't send* to just watch.
4. **Start** — the video plays with the ROIs boxed; the parsed values appear below and stream to the map.

**On the TAK client (ATAK/iTAK/WinTAK):** enable **Mesh Network** and make sure the device is on the **same Wi‑Fi**. The aircraft (`EAGLE`) and target (`CAMERA`) appear and move live.

### Command line (`run_headless.py`)

```bash
python run_headless.py --preview --video path/to/feed.mp4   # windowed preview + send
python run_headless.py --no-send --ticks 5 --video feed.mp4 # parse/print only, no transmit
```

## Configuration

- **ROIs** — per-field boxes; drawn in the GUI and stored as JSON. Defaults suit the sample FLIR layout; draw your own for any other sensor.
- **TAK** — mesh multicast group/port, editable in the GUI.
- Your last source, TAK settings and ROIs persist between runs (`app_settings.json`).

## Engineering notes

A few decisions that make Vantage fast and accurate:

- **Recognition-only OCR.** The overlay fields sit at fixed positions, so running text *detection* on every frame is wasted work. Skipping it and recognizing the known crops directly cut a full-frame pass from **~2.2 s to ~0.57 s (≈4×)** with identical output.
- **OCR in a separate process.** CPU-bound OCR in a background *thread* still stalls a Python GUI (the GIL). Vantage runs OCR in a separate **process** and passes cropped ROIs across, so the video plays at native frame rate no matter how long a recognition pass takes.
- **A parser that repairs, not discards.** OCR damages coordinate text in predictable ways — a misread degree symbol becomes a stray digit, the trailing hemisphere letter (`W`/`E`) gets dropped, a period bleeds in after `N`. Because the format is known (`DD°MM'SS.ss"`), Vantage re-imposes that structure and **fixes** these reads instead of throwing them away. Validated across **1,339 frames of real footage: 0 regressions on good reads, 32 of 33 damaged reads recovered**, and genuinely unreadable frames correctly refused rather than guessed.
- **Read the source directly.** Feeding the app the original file/stream (rather than a re-encoded H.264 relay) preserves the sharp small text OCR depends on.

## Project layout

```
app.py               GUI application (Tkinter)
run_headless.py      command-line runner / preview
ocr_engine.py        OCR + field parsing (the reusable engine)
coordinate_parser.py DMS parsing & repair
tak_cot.py           Cursor-on-Target message building
requirements.txt     pinned dependencies
legacy/              earlier prototypes (kept for reference, unused)
```

## Roadmap / limitations

- CoT is sent over the **TAK mesh multicast** group; unicast and NMEA-GPS output modes are on the roadmap.
- OCR runs on **CPU** (~1–2 updates/sec across nine fields); GPU is optional.
- On Windows, a direct **window-capture** path (Windows.Graphics.Capture) is planned so screen/window sources work without OBS.

## Author

**Yousof Montasser Osman** — AI Engineer.

Built as part of real-time FLIR HUD OCR & live-map work.

- ✉️ yousofmontasser@yahoo.com
- 💼 [linkedin.com/in/yousof-montasser](https://www.linkedin.com/in/yousof-montasser-6b24a720b)
- 💻 [github.com/Yousof-Montasser](https://github.com/Yousof-Montasser)

## License

[MIT](LICENSE) © 2026 Yousof Montasser Osman
