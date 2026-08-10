"""
app.py
======

Tkinter GUI for the OCR -> TAK pipeline. (Working title; final name TBD.)

Design (macOS-safe):
  * MAIN thread   -> Tkinter UI + video drawn to a Canvas (GUI must be main-thread).
  * READER thread -> pulls frames from the source (file or stream) into latest_frame,
                     paced to real time for files; handles pause / seek / loop.
  * OCR PROCESS   -> a separate process (multiprocessing spawn) recognizes the cropped
                     ROIs and sends CoT, so OCR never stalls the video (beats the GIL).
                     Reuses run_headless.ocr_process — the same tested worker as the CLI.

UI uses ttk with the 'clam' theme so a dark palette renders correctly on macOS
(native tk.Button ignores background colours).

Source can be a local video file (Browse) OR a stream address / URL (e.g. an OBS-
published stream). Playback controls (pause / -5s / +5s) apply to file sources.
ROIs are configurable and saved to JSON; the last-used settings + ROIs persist.
"""

import json
import os
import queue
import sys
import threading
import time
import traceback
import multiprocessing as mp

import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import cv2
from PIL import Image, ImageTk

from ocr_engine import DEFAULT_ROIS, crop_rois
import run_headless as rh


# ---- calm dark (Nord-ish) palette --------------------------------------
BG = "#2e3440"        # window base
PANEL = "#3b4252"     # entries / sunken fields
BTN = "#434c5e"       # button face
BTN_HI = "#4c566a"    # button hover / active
FG = "#e5e9f0"        # primary text
MUTED = "#8fa1b3"     # secondary text
GREEN = "#a3be8c"     # start
GREEN_HI = "#b5cc9e"
RED = "#bf616a"       # stop
RED_HI = "#cf737c"
ACC = "#88c0d0"       # info accent
DARKTXT = "#2e3440"   # dark text on coloured buttons
CANVAS_BG = "#242933"

CANVAS_W, CANVAS_H = 960, 540

ROI_FIELDS = list(DEFAULT_ROIS.keys())
DEFAULT_ROI_CONFIG = "roi_config.json"
SETTINGS_FILE = "app_settings.json"


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Vantage")
        self.configure(bg=BG)
        self.minsize(940, 660)
        self.geometry("1120x780")

        self.settings = self._load_settings()

        # capture / playback state
        self.cap = None
        self.fps = 30.0
        self.is_file = False
        self.latest_frame = None
        self.frame_lock = threading.Lock()
        self.reader_thread = None
        self.reader_stop = threading.Event()
        self.paused = False
        self.seek_delta = None
        self.running = False

        # OCR child process + queues
        self.ocr_proc = None
        self.crop_q = None
        self.result_q = None
        self.results = {}
        self.frame_counter = 0
        self._imgtk = None

        # ROIs: remembered from settings, else a saved config file, else defaults
        if self.settings.get("rois"):
            self.rois = {k: tuple(v) for k, v in self.settings["rois"].items()}
        else:
            self.rois = self._load_default_rois()

        self._setup_style()
        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.report_callback_exception = self._log_exc

    def _log_exc(self, exc, val, tb):
        """Capture any Tk callback error instead of dying silently — log it and
        keep running."""
        msg = "".join(traceback.format_exception(exc, val, tb))
        try:
            with open("vantage_error.log", "a") as f:
                f.write(msg + "\n")
        except Exception:
            pass
        sys.stderr.write(msg)
        sys.stderr.flush()
        try:
            self._set_status("Error (see vantage_error.log): " + str(val)[:80])
        except Exception:
            pass

    # -------------------------------------------------------------- settings
    def _load_settings(self):
        if os.path.exists(SETTINGS_FILE):
            try:
                with open(SETTINGS_FILE) as f:
                    return json.load(f)
            except Exception:
                pass
        return {}

    def _save_settings(self):
        try:
            data = {
                "source": self.source_var.get(),
                "group": self.group_var.get(),
                "port": self.port_var.get(),
                "nosend": self.nosend_var.get(),
                "rois": {k: list(v) for k, v in self.rois.items()},
            }
            with open(SETTINGS_FILE, "w") as f:
                json.dump(data, f, indent=2)
        except Exception:
            pass

    def _load_default_rois(self):
        if os.path.exists(DEFAULT_ROI_CONFIG):
            try:
                with open(DEFAULT_ROI_CONFIG) as f:
                    return {k: tuple(v) for k, v in json.load(f).items()}
            except Exception:
                pass
        return dict(DEFAULT_ROIS)

    # ----------------------------------------------------------------- style
    def _setup_style(self):
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TFrame", background=BG)
        style.configure("TLabel", background=BG, foreground=FG)
        style.configure("Muted.TLabel", background=BG, foreground=ACC)
        style.configure("TCheckbutton", background=BG, foreground=FG, focuscolor=BG)
        style.map("TCheckbutton", background=[("active", BG)], foreground=[("active", FG)])
        style.configure("TEntry", fieldbackground=PANEL, foreground=FG, insertcolor=FG,
                        bordercolor=PANEL, lightcolor=PANEL, darkcolor=PANEL)
        # buttons
        for name, face, hi, txt in (("TButton", BTN, BTN_HI, FG),
                                    ("Start.TButton", GREEN, GREEN_HI, DARKTXT),
                                    ("Stop.TButton", RED, RED_HI, DARKTXT)):
            style.configure(name, background=face, foreground=txt, borderwidth=0,
                            focuscolor=face, padding=(12, 7), relief="flat")
            style.map(name,
                      background=[("active", hi), ("disabled", PANEL), ("pressed", hi)],
                      foreground=[("disabled", MUTED)])

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        pad = {"padx": 6, "pady": 5}

        # Header — name + tagline
        hdr = ttk.Frame(self)
        hdr.pack(side=tk.TOP, fill=tk.X, padx=8, pady=(8, 0))
        ttk.Label(hdr, text="Vantage", font=("Helvetica", 18, "bold")).pack(side=tk.LEFT)
        ttk.Label(hdr, text="   real-time OCR → live TAK map", style="Muted.TLabel").pack(side=tk.LEFT)

        # Row 0 — source
        src = ttk.Frame(self)
        src.pack(side=tk.TOP, fill=tk.X, **pad)
        ttk.Label(src, text="Source (file or stream URL):").pack(side=tk.LEFT)
        self.source_var = tk.StringVar(value=self.settings.get("source", ""))
        ttk.Entry(src, textvariable=self.source_var, width=52).pack(side=tk.LEFT, padx=6)
        ttk.Button(src, text="Browse…", command=self.on_browse).pack(side=tk.LEFT)

        # Row 1 — TAK settings + start/stop
        cfg = ttk.Frame(self)
        cfg.pack(side=tk.TOP, fill=tk.X, **pad)
        ttk.Label(cfg, text="Mesh group:").pack(side=tk.LEFT)
        self.group_var = tk.StringVar(value=self.settings.get("group", rh.MCAST_GROUP))
        ttk.Entry(cfg, textvariable=self.group_var, width=13).pack(side=tk.LEFT, padx=(2, 8))
        ttk.Label(cfg, text="Port:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar(value=str(self.settings.get("port", rh.MCAST_PORT)))
        ttk.Entry(cfg, textvariable=self.port_var, width=7).pack(side=tk.LEFT, padx=(2, 8))
        self.nosend_var = tk.BooleanVar(value=bool(self.settings.get("nosend", False)))
        ttk.Checkbutton(cfg, text="Don't send (test)", variable=self.nosend_var).pack(side=tk.LEFT, padx=6)
        self.start_btn = ttk.Button(cfg, text="Start", command=self.on_start, style="Start.TButton")
        self.start_btn.pack(side=tk.RIGHT, padx=4)
        self.stop_btn = ttk.Button(cfg, text="Stop", command=self.on_stop, style="Stop.TButton",
                                   state=tk.DISABLED)
        self.stop_btn.pack(side=tk.RIGHT, padx=4)

        # Row 2 — ROI config
        roi = ttk.Frame(self)
        roi.pack(side=tk.TOP, fill=tk.X, **pad)
        ttk.Label(roi, text="ROIs:").pack(side=tk.LEFT)
        ttk.Button(roi, text="Set ROIs…", command=self.on_set_rois).pack(side=tk.LEFT, padx=4)
        ttk.Button(roi, text="Save ROIs…", command=self.on_save_rois).pack(side=tk.LEFT, padx=4)
        ttk.Button(roi, text="Load ROIs…", command=self.on_load_rois).pack(side=tk.LEFT, padx=4)
        self.roi_label = ttk.Label(roi, text=self._roi_summary(), style="Muted.TLabel")
        self.roi_label.pack(side=tk.LEFT, padx=10)

        # Bottom cluster — packed to the BOTTOM (reverse visual order) so the
        # canvas can expand into the middle. Order bottom→top: info, status, controls.
        self.info = ttk.Label(self, text="", style="Muted.TLabel", anchor="w",
                              justify="left", font=("Menlo", 11))
        self.info.pack(side=tk.BOTTOM, fill=tk.X, padx=8, pady=(0, 8))
        self.status = ttk.Label(self, text="Idle — choose a source and press Start", anchor="w")
        self.status.pack(side=tk.BOTTOM, fill=tk.X, padx=8)
        ctr = ttk.Frame(self)
        ctr.pack(side=tk.BOTTOM, pady=6)
        self.pause_btn = ttk.Button(ctr, text="Pause", command=self.on_pause, state=tk.DISABLED)
        self.pause_btn.pack(side=tk.LEFT, padx=4)
        self.back_btn = ttk.Button(ctr, text="« 5s", command=lambda: self.on_seek(-5), state=tk.DISABLED)
        self.back_btn.pack(side=tk.LEFT, padx=4)
        self.fwd_btn = ttk.Button(ctr, text="5s »", command=lambda: self.on_seek(5), state=tk.DISABLED)
        self.fwd_btn.pack(side=tk.LEFT, padx=4)

        # Video canvas — fills all space between the top controls and the bottom cluster
        self.canvas = tk.Canvas(self, width=CANVAS_W, height=CANVAS_H, bg=CANVAS_BG, highlightthickness=0)
        self.canvas.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=6, pady=6)

    def _roi_summary(self):
        return f"{len(self.rois)}/{len(ROI_FIELDS)} fields configured"

    # -------------------------------------------------------------- actions
    def on_browse(self):
        path = filedialog.askopenfilename(
            title="Select video",
            filetypes=[("Video", "*.mp4 *.avi *.mkv *.mov *.ts *.m4v"), ("All files", "*.*")])
        if path:
            self.source_var.set(path)

    def on_start(self):
        if self.running:
            return
        src = self.source_var.get().strip()
        if not src:
            self._set_status("Enter a video file path or a stream URL first.")
            return
        cap = cv2.VideoCapture(src)
        if not cap.isOpened():
            self._set_status(f"Cannot open source: {src}")
            return
        self.cap = cap
        self.fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        self.is_file = os.path.exists(src)

        self._start_ocr_child()

        self.reader_stop.clear()
        self.paused = False
        self.seek_delta = None
        self.frame_counter = 0
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()

        self.running = True
        self._set_running_ui(True)
        self._set_status(f"Running{' (not sending)' if self.nosend_var.get() else ''} — "
                         f"{os.path.basename(src) if self.is_file else src}")
        self._save_settings()
        self._update_loop()

    def on_stop(self):
        self.running = False
        self.reader_stop.set()
        if self.reader_thread:
            self.reader_thread.join(timeout=1.0)
        self._stop_ocr_child()
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        self._set_running_ui(False)
        self._set_status("Stopped.")

    def on_pause(self):
        self.paused = not self.paused
        self.pause_btn.config(text="Resume" if self.paused else "Pause")

    def on_seek(self, seconds):
        self.seek_delta = seconds

    def on_close(self):
        self._save_settings()
        try:
            self.on_stop()
        finally:
            self.destroy()

    # --------------------------------------------------------------- ROIs
    def on_set_rois(self):
        with self.frame_lock:
            frame = None if self.latest_frame is None else self.latest_frame.copy()
        if frame is None:
            self._set_status("Start a source first so there's a frame to draw on.")
            return
        was_paused = self.paused
        self.paused = True
        new = dict(self.rois)
        win = "Set ROIs — drag a box, ENTER to confirm (empty = keep current), ESC to finish"
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        for field in ROI_FIELDS:
            disp = frame.copy()
            cv2.putText(disp, f"ROI for: {field}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX,
                        1.0, (0, 255, 255), 2)
            r = cv2.selectROI(win, disp, showCrosshair=False, fromCenter=False)
            x, y, w, h = [int(v) for v in r]
            if w > 0 and h > 0:
                new[field] = (x, y, w, h)
            if (cv2.waitKey(1) & 0xFF) == 27:
                break
        cv2.destroyWindow(win)
        cv2.waitKey(1)
        self.rois = new
        self.roi_label.config(text=self._roi_summary())
        self._set_status("ROIs updated. 'Save ROIs…' to export them; they also persist between runs.")
        if self.running:
            self._restart_ocr_child()
        self.paused = was_paused

    def on_save_rois(self):
        path = filedialog.asksaveasfilename(
            title="Save ROI config", defaultextension=".json",
            initialfile=DEFAULT_ROI_CONFIG, filetypes=[("ROI config", "*.json")])
        if not path:
            return
        try:
            with open(path, "w") as f:
                json.dump({k: list(v) for k, v in self.rois.items()}, f, indent=2)
            self._set_status(f"Saved ROIs → {os.path.basename(path)}")
        except Exception as e:
            messagebox.showerror("Save failed", str(e))

    def on_load_rois(self):
        path = filedialog.askopenfilename(title="Load ROI config", filetypes=[("ROI config", "*.json")])
        if not path:
            return
        try:
            with open(path) as f:
                self.rois = {k: tuple(v) for k, v in json.load(f).items()}
            self.roi_label.config(text=self._roi_summary())
            self._set_status(f"Loaded ROIs ← {os.path.basename(path)}")
            if self.running:
                self._restart_ocr_child()
        except Exception as e:
            messagebox.showerror("Load failed", str(e))

    # ----------------------------------------------------------- OCR child
    def _start_ocr_child(self):
        try:
            port = int(self.port_var.get())
        except ValueError:
            port = rh.MCAST_PORT
        ctx = mp.get_context("spawn")
        self.crop_q = ctx.Queue(maxsize=1)
        self.result_q = ctx.Queue(maxsize=1)
        self.results = {}
        cfg = {"group": self.group_var.get().strip(), "port": port,
               "no_send": self.nosend_var.get(), "iface": rh.local_ip(),
               "rois": self.rois}
        self.ocr_proc = ctx.Process(target=rh.ocr_process, args=(self.crop_q, self.result_q, cfg), daemon=True)
        self.ocr_proc.start()

    def _stop_ocr_child(self):
        if self.crop_q is not None:
            rh.put_latest(self.crop_q, None)
        if self.ocr_proc is not None:
            self.ocr_proc.join(timeout=2.0)
            if self.ocr_proc.is_alive():
                self.ocr_proc.terminate()
        self.ocr_proc = None

    def _restart_ocr_child(self):
        self._stop_ocr_child()
        self._start_ocr_child()

    # -------------------------------------------------------------- threads
    def _reader_loop(self):
        period = 1.0 / self.fps if self.fps else 0.033
        while not self.reader_stop.is_set() and self.cap is not None:
            if self.seek_delta is not None and self.is_file:
                pos = self.cap.get(cv2.CAP_PROP_POS_MSEC)
                self.cap.set(cv2.CAP_PROP_POS_MSEC, max(0.0, pos + self.seek_delta * 1000))
                self.seek_delta = None
            if self.paused:
                time.sleep(0.03)
                continue
            ret, frame = self.cap.read()
            if not ret:
                if self.is_file:
                    self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                time.sleep(0.05)
                continue
            with self.frame_lock:
                self.latest_frame = frame
            time.sleep(period if self.is_file else 0.001)

    # ------------------------------------------------------------- UI loop
    def _update_loop(self):
        if not self.running:
            return
        try:
            with self.frame_lock:
                frame = self.latest_frame
            if frame is not None:
                self.frame_counter += 1
                push_every = max(1, int(self.fps // 5))
                if self.frame_counter % push_every == 0 and self.crop_q is not None:
                    rh.put_latest(self.crop_q, crop_rois(frame, self.rois))
                self._draw(frame)
            if self.result_q is not None:
                try:
                    while True:
                        self.results = self.result_q.get_nowait()
                except queue.Empty:
                    pass
            self._update_info()
        except Exception:
            self._log_exc(*sys.exc_info())        # log, never let the loop die
        finally:
            if self.running:
                self.after(max(15, int(1000 / self.fps)) if self.fps else 33, self._update_loop)

    def _draw(self, frame):
        # scale the video to the CURRENT canvas size (so it fills the window)
        cw = self.canvas.winfo_width()
        ch = self.canvas.winfo_height()
        if cw < 10 or ch < 10:                      # not laid out yet
            cw, ch = CANVAS_W, CANVAS_H
        disp = rh.render_preview(frame, self.results, self.rois, max_w=cw, max_h=ch, show_text=False)
        rgb = cv2.cvtColor(disp, cv2.COLOR_BGR2RGB)
        self._imgtk = ImageTk.PhotoImage(Image.fromarray(rgb))
        self.canvas.delete("all")
        self.canvas.create_image(cw // 2, ch // 2, image=self._imgtk, anchor="center")

    def _update_info(self):
        r = self.results
        pl = r.get("location") or (None, None)
        tg = r.get("camera_location") or (None, None)
        pls = f"{pl[0]:.6f}, {pl[1]:.6f}" if None not in pl else "—"
        tgs = f"{tg[0]:.6f}, {tg[1]:.6f}" if None not in tg else "—"
        sent = r.get("_sent")
        sent_s = ", ".join(sent) if sent else ("(starting OCR…)" if not r else "none")
        self.info.config(text=(f"PLANE {pls}   TARGET {tgs}   "
                               f"alt={r.get('altitude')}ft hdg={r.get('heading')}   CoT→ {sent_s}"))

    # --------------------------------------------------------------- helpers
    def _set_status(self, text):
        self.status.config(text=text)

    def _set_running_ui(self, running):
        self.start_btn.config(state=tk.DISABLED if running else tk.NORMAL)
        self.stop_btn.config(state=tk.NORMAL if running else tk.DISABLED)
        ctrl_state = tk.NORMAL if (running and self.is_file) else tk.DISABLED
        self.pause_btn.config(state=ctrl_state, text="Pause")
        self.back_btn.config(state=ctrl_state)
        self.fwd_btn.config(state=ctrl_state)


def main():
    App().mainloop()


if __name__ == "__main__":
    main()
