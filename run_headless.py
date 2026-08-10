"""
run_headless.py
===============

Command-line runner for the OCR -> CoT pipeline (reads a video FILE directly;
no OBS / no UDP in). A thin layer over the shared modules:

    ocr_engine.py   -> OCR + parsing (the reusable engine)
    tak_cot.py      -> CoT message building
    coordinate_parser.py -> DMS repair/parsing

Modes:
  * default (headless): read frames, OCR the fixed ROIs every interval, send CoT.
  * --preview:          play the video in a window at native fps on the MAIN thread,
                        while a SEPARATE PROCESS does the OCR + CoT sending. Using a
                        process (not a thread) sidesteps the Python GIL, so the video
                        stays smooth no matter how long OCR takes.

Output: CoT XML (plane + target) to the TAK mesh multicast group; iTAK with
"Mesh Network" enabled picks it up on the same Wi-Fi.
"""

import argparse
import queue
import socket

import cv2

from ocr_engine import OCRPipeline, DEFAULT_ROIS, crop_rois
from coordinate_parser import format_dms
from tak_cot import cot_for


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------
DEFAULT_VIDEO = "Full HD FLIR Footage Multi-Jurisdictional Pursuit in Washington - Real World Police (1080p).mp4"

MCAST_GROUP = "239.2.3.1"   # TAK mesh multicast (iTAK "Mesh Network" listens here)
MCAST_PORT = 6969

CALLSIGN = "EAGLE"     # plane uid / callsign
TARGET_UID = "CAMERA"  # target uid / callsign


# ---------------------------------------------------------------------------
# Networking helpers
# ---------------------------------------------------------------------------
def local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    except Exception:
        return "127.0.0.1"
    finally:
        s.close()


def make_mcast_socket(iface_ip):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
    try:
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(iface_ip))
    except OSError:
        pass
    return sock


def send_parsed(parsed, sock, group, port):
    """Build the CoT for a parsed result and send it. Records which events went
    out under parsed['_sent']. Returns parsed."""
    sent = []
    for label, xml in cot_for(parsed, CALLSIGN, TARGET_UID):
        if sock:
            sock.sendto(xml.encode("utf-8"), (group, port))
        sent.append(label)
    parsed["_sent"] = sent
    return parsed


def put_latest(q, item):
    """Keep only the newest item in a maxsize=1 queue (drop stale)."""
    try:
        q.put_nowait(item)
    except queue.Full:
        try:
            q.get_nowait()
        except queue.Empty:
            pass
        try:
            q.put_nowait(item)
        except queue.Full:
            pass


# ---------------------------------------------------------------------------
# Reporting / preview rendering
# ---------------------------------------------------------------------------
def print_tick(parsed, label=""):
    pl = parsed.get("location") or (None, None)
    tg = parsed.get("camera_location") or (None, None)
    print(f"[tick {label}]".rstrip())
    if pl[0] is not None and pl[1] is not None:
        print(f"  plane : {format_dms(pl[0],'N' if pl[0]>=0 else 'S')}  "
              f"{format_dms(pl[1],'E' if pl[1]>=0 else 'W')}  ({pl[0]:.6f}, {pl[1]:.6f})")
    else:
        print("  plane : -- unparsed --")
    if tg[0] is not None and tg[1] is not None:
        print(f"  target: {format_dms(tg[0],'N' if tg[0]>=0 else 'S')}  "
              f"{format_dms(tg[1],'E' if tg[1]>=0 else 'W')}  ({tg[0]:.6f}, {tg[1]:.6f})")
    else:
        print("  target: -- unparsed --")
    print(f"  alt={parsed.get('altitude')}ft hdg={parsed.get('heading')} "
          f"tgt_alt={parsed.get('target_alt')}ft slant={parsed.get('slant')}m "
          f"elev={parsed.get('elevation')} az={parsed.get('azimuth')} time={parsed.get('time')}")
    print(f"  CoT sent: {parsed.get('_sent') or 'nothing (no valid coords)'}\n")


def render_preview(frame, results, rois=DEFAULT_ROIS, max_w=1280, max_h=720, show_text=True):
    """Scale a frame to fit and draw the ROI boxes. When show_text is True (CLI
    preview window, which has no info panel) also overlay the parsed values;
    the GUI passes show_text=False since it shows them below the video."""
    h, w = frame.shape[:2]
    scale = min(max_w / w, max_h / h)
    disp = cv2.resize(frame, (int(w * scale), int(h * scale)))
    for x, y, bw, bh in rois.values():
        cv2.rectangle(disp, (int(x * scale), int(y * scale)),
                      (int((x + bw) * scale), int((y + bh) * scale)), (0, 255, 0), 1)
    if show_text:
        pl = results.get("location") or (None, None)
        tg = results.get("camera_location") or (None, None)
        lines = [
            f"PLANE  {pl[0]:.6f}, {pl[1]:.6f}" if None not in pl else "PLANE  --",
            f"TARGET {tg[0]:.6f}, {tg[1]:.6f}" if None not in tg else "TARGET --",
            f"alt={results.get('altitude')}ft hdg={results.get('heading')} "
            f"slant={results.get('slant')}m elev={results.get('elevation')} az={results.get('azimuth')}",
            f"CoT -> {results.get('_sent') if '_sent' in results else '(starting OCR...)'}    [q]=quit",
        ]
        y0 = 22
        for ln in lines:
            cv2.putText(disp, ln, (10, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(disp, ln, (10, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
            y0 += 24
    return disp


# ---------------------------------------------------------------------------
# Preview: OCR runs in a SEPARATE PROCESS (beats the GIL)
# ---------------------------------------------------------------------------
def ocr_process(crop_q, result_q, cfg):
    """Child process: recognize latest crops as fast as it can, send CoT."""
    pipeline = OCRPipeline(rois=cfg.get("rois"))
    sock = None if cfg["no_send"] else make_mcast_socket(cfg["iface"])
    n = 0
    while True:
        crops = crop_q.get()                 # block for work
        try:                                 # then fast-forward to the newest
            while True:
                crops = crop_q.get_nowait()
        except queue.Empty:
            pass
        if crops is None:                    # shutdown sentinel
            break
        # A bad OCR read on a single frame must never kill this process.
        try:
            parsed = pipeline.process_crops(crops)
            send_parsed(parsed, sock, cfg["group"], cfg["port"])
            n += 1
            print_tick(parsed, label=str(n))
            put_latest(result_q, parsed)
        except Exception:
            import traceback
            print("[ocr_process] tick error (continuing):")
            traceback.print_exc()
    if sock:
        sock.close()


# ---------------------------------------------------------------------------
# Runners
# ---------------------------------------------------------------------------
def _run_headless(cap, fps, args, iface):
    print("Initializing recognition-only OCR (CPU)...")
    pipeline = OCRPipeline()
    sock = None if args.no_send else make_mcast_socket(iface)
    frame_step = max(1, int(round(args.interval * fps)))
    print(f"Video: {fps:.2f} fps, OCR every {args.interval}s (~{frame_step} frames)\n")
    frame_idx = tick = 0
    while True:
        ret, frame = cap.read()
        if not ret:
            print("End of video.")
            break
        frame_idx += 1
        if frame_idx % frame_step != 0:
            continue
        tick += 1
        parsed = pipeline.process_frame(frame)
        send_parsed(parsed, sock, args.group, args.port)
        print_tick(parsed, label=f"{tick} t={frame_idx/fps:.1f}s")
        if args.ticks and tick >= args.ticks:
            break
    if sock:
        sock.close()


def _run_preview(cap, fps, args, iface):
    import multiprocessing as mp
    ctx = mp.get_context("spawn")
    crop_q = ctx.Queue(maxsize=1)
    result_q = ctx.Queue(maxsize=1)
    cfg = {"group": args.group, "port": args.port, "no_send": args.no_send, "iface": iface}
    proc = ctx.Process(target=ocr_process, args=(crop_q, result_q, cfg), daemon=True)
    proc.start()

    print(f"Video: {fps:.2f} fps. Preview window open; OCR runs in a separate process.")
    print("Press 'q' or ESC in the window to stop.\n")

    results = {}
    delay = max(1, int(1000 / fps))                 # ~real-time playback + GUI pump
    push_every = max(1, int(round(fps / 10)))       # offer crops to OCR ~10x/sec
    win = "OCR -> TAK  (live preview)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    idx = 0
    try:
        while True:
            ret, frame = cap.read()
            if not ret:                              # loop the clip
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                continue
            idx += 1
            if idx % push_every == 0:
                put_latest(crop_q, crop_rois(frame, DEFAULT_ROIS))
            try:                                     # pull newest OCR result
                while True:
                    results = result_q.get_nowait()
            except queue.Empty:
                pass
            cv2.imshow(win, render_preview(frame, results))
            if (cv2.waitKey(delay) & 0xFF) in (ord("q"), 27):
                break
    finally:
        put_latest(crop_q, None)
        proc.join(timeout=2)
        if proc.is_alive():
            proc.terminate()
        cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", default=DEFAULT_VIDEO)
    ap.add_argument("--interval", type=float, default=1.0, help="(headless) seconds between OCR ticks")
    ap.add_argument("--ticks", type=int, default=0, help="(headless) stop after N ticks")
    ap.add_argument("--group", default=MCAST_GROUP)
    ap.add_argument("--port", type=int, default=MCAST_PORT)
    ap.add_argument("--preview", action="store_true", help="live video window; OCR in a separate process")
    ap.add_argument("--no-send", action="store_true", help="parse/print only, do not transmit")
    args = ap.parse_args()

    iface = local_ip()
    print(f"Local interface IP: {iface}  ->  multicast {args.group}:{args.port}"
          f"{'  (SEND DISABLED)' if args.no_send else ''}")

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        print(f"ERROR: cannot open video: {args.video}")
        return
    fps = cap.get(cv2.CAP_PROP_FPS) or 29.97

    if args.preview:
        _run_preview(cap, fps, args, iface)
    else:
        _run_headless(cap, fps, args, iface)

    cap.release()


if __name__ == "__main__":
    main()
