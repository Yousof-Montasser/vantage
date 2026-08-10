# path: ocr_full_app_paddle_ui.py
"""
Full OCR application (PaddleOCR) with Tkinter dark GUI and embedded preview.
Includes:
- Real FPS playback with reader thread.
- ROI selection and saving.
- Parsing logic, last valid values, CoT XML building, and UDP sending restored from original code.
"""

import os
import json
import threading
import time
import socket
import cv2
import re
from paddleocr import PaddleOCR
from PIL import Image, ImageTk
import tkinter as tk
from tkinter import filedialog, messagebox
from datetime import datetime, timedelta
import paddle


CONFIG_FILE = "config.json"
ROI_FIELDS = [
    "Plane Location",
    "Target Location",
    "Angle",
    "Altitude",
    "Time",
    "Heading",
    "Target Altitude",
    "Slant",
    "Elevation",
    "Azimuth"
]

BG = "#2e2e2e"
FG = "#e6e6e6"
BTN_BG = "#3a3a3a"
BTN_FG = "#ffffff"
CANVAS_BG = "#111111"

tak_host = "localhost"
tak_port = 12345
cot_port = 4242

# ---------------- Parsing helpers from original code ----------------
# def parse_latlon(text: str):
#     try:
#         text = text.replace(" ", "")
#         lat, lon = text.split("N")
#         lat = lat.strip("'").replace("°", "")
#         lon = lon.strip().replace("E", "")
#         return text
#     except:
#         return text

import sys, os

# def resource_path(relative_path):
#     if hasattr(sys, "_MEIPASS"):
#         return os.path.join(sys._MEIPASS, relative_path)
#     return os.path.abspath(relative_path)



def parse_time(text: str):
    try:
        return datetime.strptime(text.strip(), "%H:%M:%S").strftime("%H:%M:%S")
    except:
        return text

def parse_number(text: str):

    try:
        return "".join([c for c in text if c.isdigit()])
    except:
        return text
    

# ---------------- New Parsing from original code ----------------

# def text_to_coordinates(self, n_text, e_text):
#     """
#     Convert OCR'd N/E coordinate strings into standard DMS,
#     then into decimal degrees.
#     Example:
#         "3100618.93N", "341059.49E" → (31.10526, 34.18319)
#     """

#     def normalize(coord_text):
#         # Extract numbers and direction (e.g. 3100618.93N -> ("3100618.93", "N"))
#         match = re.match(r"(\d+(?:\.\d+)?)([NSEW])", coord_text.strip(), re.IGNORECASE)
#         if not match:
#             return None, None
#         return match.group(1), match.group(2).upper()

#     n_val, n_dir = normalize(n_text)
#     e_val, e_dir = normalize(e_text)

#     if not n_val or not e_val:
#         return None, None

#     # Split into degrees, minutes, seconds
#     def split_dms(val):
#         if len(val) >= 7:  # e.g. "3100618.93"
#             deg = int(val[:2])
#             minutes = int(val[2:4])
#             seconds = float(val[4:])
#         elif len(val) >= 6:  # e.g. "341059.49"
#             deg = int(val[:2])
#             minutes = int(val[2:4])
#             seconds = float(val[4:])
#         else:
#             return None
#         return f"{deg}°{minutes}'{seconds}\""

#     n_dms = split_dms(n_val) + n_dir
#     e_dms = split_dms(e_val) + e_dir

#     # Convert to decimal
#     n_decimal = self.dms_to_decimal(n_dms)
#     e_decimal = self.dms_to_decimal(e_dms)

#     return n_decimal, e_decimal

# def parse_latlon(text: str):
#     """
#     Parse OCR lat/lon like '3100618.93N341059.49E' into (lat, lon) decimal degrees.
#     """
#     try:
#         text = text.replace(" ", "")
#         match = re.match(r"(\d+(?:\.\d+)?)N(\d+(?:\.\d+)?)E", text)
#         if not match:
#             return None, None

#         lat_str, lon_str = match.groups()
#         lat = split_dms(lat_str, "N")
#         lon = split_dms(lon_str, "E")
#         return lat, lon
#     except Exception as e:
#         print(f"parse_latlon error: {e} | text={text}")
#         return None, None


# def split_dms(val: str, direction: str):
#     """
#     Convert OCR DMS string (like '3100618.93') into decimal degrees.
#     """
#     # Degrees = first 2 digits
#     deg = int(val[:2])
#     # Minutes = next 2 digits
#     minutes = int(val[2:4])
#     # Seconds = remaining (may include decimal part)
#     seconds = float(val[4:])

#     decimal = deg + minutes/60 + seconds/3600
#     if direction in ("S", "W"):
#         decimal = -decimal
#     return decimal

def decimal_to_dms(coord_text, default_direction):
    result = ""
    def has_two_chars_after_dot(s):
        return bool(re.search(r'\.\w{2}(?!\w)', s))

    for char in coord_text:
        if char.isdigit() or char == ".":
            result += char
    if len(result) >= 10:
        if default_direction == "W":
            return f"{result[:3]}°{result[3:5]}'{result[5:]}\"{default_direction}"
        else:
            return f"{result[:2]}°{result[3:5]}'{result[5:]}\"{default_direction}"
    elif len(result) == 8 and has_two_chars_after_dot(result):
        return f"{result[:1]}°{result[1:3]}'{result[3:]}\"{default_direction}"
    return f"{result[:2]}°{result[2:4]}'{result[4:]}\"{default_direction}"

def text_to_coordinates(n_text, e_text):
    n_coord = decimal_to_dms(n_text[:-1], n_text[-1])
    e_coord = decimal_to_dms(e_text[:-1], e_text[-1])
    return n_coord, e_coord

def dms_to_decimal(dms):
    degrees, minutes, seconds, direction = map(
        lambda x: x.strip(), dms.replace("°", " ").replace("'", " ").replace("\"", " ").split()
    )
    decimal = float(degrees) + (float(minutes) / 60) + (float(seconds) / 3600)
    if direction in ['S', 'W']:
        decimal = -decimal
    return decimal

# def parse_latlon(text):
#     """
#     Parse OCR text like '3100618.93N341059.49E'
#     into (lat, lon) decimal degrees.
#     """
#     try:
#         text = text.replace(" ", "").replace("°", "").replace('"', "").replace("'", "")
    
#         if "N" not in text or "E" not in text:
#             print(f"parse_latlon skipped (missing N or E) | text={text}")
#             return None, None
#         lat_text, lon_text = text.split("N", 1)
#         n_text = lat_text + "N"
#         e_text = lon_text  # already ends with E

#         # Basic validation: lat must have 2 deg digits, lon must have 3
#         if len(n_text) < 6 or len(e_text) < 7:
#             print(f"parse_latlon skipped (too short) | n={n_text}, e={e_text}")
#             return None, None
        
#         n_dms, e_dms = text_to_coordinates(n_text, e_text)
#         lat = dms_to_decimal(n_dms)
#         lon = dms_to_decimal(e_dms)

#         return lat, lon

#     except Exception as e:
#         print(f"parse_latlon error: {e} | text={text}")
#         return None, None

def parse_latlon(text):
    """
    Parse OCR text like '3100618.93N341059.49E' into (lat, lon) decimal degrees.
    Supports all hemispheres: N/E, N/W, S/E, S/W.
    Returns (lat, lon) in decimal degrees, or (None, None) if invalid.
    """
    try:
        # Clean up common OCR artifacts
        text = text.replace(" ", "").replace("°", "").replace('"', "").replace("'", "")
        
        # Detect hemisphere letters
        lat_hemi = None
        lon_hemi = None
        for c in text:
            if c in "NS" and lat_hemi is None:
                lat_hemi = c
            elif c in "EW" and lon_hemi is None:
                lon_hemi = c
            if lat_hemi and lon_hemi:
                break
        
        if not lat_hemi or not lon_hemi:
            print(f"parse_latlon skipped (missing hemisphere) | text={text}")
            return None, None
        
        # Split at latitude hemisphere
        lat_text, lon_text = text.split(lat_hemi, 1)
        lat_text += lat_hemi
        lon_text += lon_hemi

        # Basic validation: lat must have 2 deg digits, lon 3 deg digits
        if len(lat_text) < 6 or len(lon_text) < 7:
            print(f"parse_latlon skipped (too short) | lat={lat_text}, lon={lon_text}")
            return None, None

        # Convert
        n_dms, e_dms = text_to_coordinates(lat_text, lon_text)
        lat = dms_to_decimal(n_dms)
        lon = dms_to_decimal(e_dms)

        return lat, lon

    except Exception as e:
        print(f"parse_latlon error: {e} | text={text}")
        return None, None

# ---------------- CoT XML builders from original code ----------------
def build_plane_cot(plane_lat, plane_lon, callsign, target_uid):
    """
    Build plane CoT XML matching the provided ground-truth format.
    Parameters:
      - plane_lat, plane_lon: floats
      - plane_alt: float (hae)
      - callsign: string (used both as uid and contact.callsign in GT)
      - time_utc_str: ISO string or HHMMSS/HH:MM:SS or datetime
      - target_uid: ignored for this GT (kept for signature compatibility)
    Returns: XML string (text) formatted like the ground truth.
    """
    # time_iso, tdt = _normalize_time_to_iso(time_utc_str)
    # stale_iso = (tdt + timedelta(seconds=10)).strftime("%Y-%m-%dT%H:%M:%S.000Z")

    tdt = datetime.utcnow().replace(microsecond=0)
    time_iso = tdt.strftime("%Y-%m-%dT%H:%M:%S.000Z")
    stale_iso = (tdt + timedelta(seconds=10)).strftime("%Y-%m-%dT%H:%M:%S.000Z")

    # NOTE: indentation and attribute order follow your ground-truth exactly.
    xml = (
f'''<event version="2.0"
        uid="{callsign}"
        type="a-f-A-M-F-Q"
        how="m-g"
        time="{time_iso}"
        start="{time_iso}"
        stale="{stale_iso}">
    <point lat="{plane_lat:.7f}" lon="{plane_lon:.7f}" hae="120.0" ce="5.0" le="5.0"/>
    <detail>
        <contact callsign="{callsign}"/>
        <takv device="OCR-FLIR" os="python" version="1.0"/>
    </detail>
    </event>''')
    return xml

def build_target_cot(target_lat, target_lon, target_uid, plane_uid):
    """
    Build target CoT XML matching the provided ground-truth format.
    Parameters:
      - target_lat, target_lon: floats
      - target_alt: float (hae)
      - target_uid: string (used as uid and contact.callsign in GT)
      - plane_uid: the plane uid to include in the link
      - time_utc_str: ISO string or HHMMSS/HH:MM:SS or datetime
    Returns: XML string (text) formatted like the ground truth.
    """
    # time_iso, tdt = _normalize_time_to_iso(time_utc_str)
    # stale_iso = (tdt + timedelta(seconds=10)).strftime("%Y-%m-%dT%H:%M:%S.000Z")

    tdt = datetime.utcnow().replace(microsecond=0)
    time_iso = tdt.strftime("%Y-%m-%dT%H:%M:%S.000Z")
    stale_iso = (tdt + timedelta(seconds=10)).strftime("%Y-%m-%dT%H:%M:%S.000Z")

    xml = (
f'''<event version="2.0"
        uid="{target_uid}"
        type="b-m-p-s-p-i"
        how="m-g"
        time="{time_iso}"
        start="{time_iso}"
        stale="{stale_iso}">
    <point lat="{target_lat:.6f}" lon="{target_lon:.7f}" hae="0.0" ce="5.0" le="5.0"/>
    <detail>
        <contact callsign="{target_uid}"/>
        <takv device="OCR-FLIR" os="python" version="1.0"/>
        <link uid="{plane_uid}" relation="p-s"/>
    </detail>
    </event>''')
    return xml

# ---------------- Main App ----------------
class OCRAppUI:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("OCR Paddle - Dark UI")
        self.root.config(bg=BG)

        self.video_path = ""
        self.cap = None
        self.fps = 25.0
        self.frame_delay_ms = 40

        self.rois = {f: [0, 0, 0, 0] for f in ROI_FIELDS}

        self.latest_frame = None
        self.frame_lock = threading.Lock()

        self.ocr = None
        self.ocr_interval_var = tk.DoubleVar(value=1.0)
        self.cot_port_var = tk.IntVar(value=4242)
        self.tak_port_var = tk.IntVar(value=12345)
        self.ocr_thread = None
        self.ocr_stop_event = threading.Event()

        self.last_valid = {f: "" for f in ROI_FIELDS}

        self.canvas_w = 960
        self.canvas_h = 540
        self.canvas_imgtk = None

        self._build_ui()
        self._load_config()
        threading.Thread(target=self._init_ocr, daemon=True).start()

        self.playing = False
        self.reader_thread = None
        self.reader_stop_event = threading.Event()

    def _build_ui(self):
        ctrl = tk.Frame(self.root, bg=BG)
        ctrl.pack(side=tk.TOP, fill=tk.X, padx=10, pady=8)

        tk.Label(ctrl, text="OCR Interval (s):", bg=BG, fg=FG).grid(row=0, column=0)
        tk.Entry(ctrl, textvariable=self.ocr_interval_var, width=8, bg=BTN_BG, fg=FG).grid(row=0, column=1)
        tk.Label(ctrl, text="COT Port:", bg=BG, fg=FG).grid(row=0, column=2)
        tk.Entry(ctrl, textvariable=self.cot_port_var, width=8, bg=BTN_BG, fg=FG).grid(row=0, column=3)
        tk.Label(ctrl, text="TAK Port:", bg=BG, fg=FG).grid(row=0, column=4)
        tk.Entry(ctrl, textvariable=self.tak_port_var, width=8, bg=BTN_BG, fg=FG).grid(row=0, column=5)

        tk.Button(ctrl, text="Select Video", command=self.on_select_video, bg=BTN_BG, fg=BTN_FG).grid(row=0, column=6, padx=6)
        tk.Button(ctrl, text="Select ROIs", command=self.on_select_rois, bg=BTN_BG, fg=BTN_FG).grid(row=0, column=7, padx=6)

        tk.Button(ctrl, text="Seek -10s", command=lambda: self.seek_relative(-10), bg=BTN_BG, fg=BTN_FG).grid(row=0, column=8, padx=6)
        tk.Button(ctrl, text="Seek +10s", command=lambda: self.seek_relative(10), bg=BTN_BG, fg=BTN_FG).grid(row=0, column=9, padx=6)

        tk.Button(ctrl, text="Start Capture", command=self.start_capture, bg="#126e00", fg=BTN_FG).grid(row=0, column=10, padx=6)
        tk.Button(ctrl, text="Stop Capture", command=self.stop_capture, bg="#7a0000", fg=BTN_FG).grid(row=0, column=11, padx=6)

        self.canvas = tk.Canvas(self.root, width=self.canvas_w, height=self.canvas_h, bg=CANVAS_BG, highlightthickness=0)
        self.canvas.pack(padx=10, pady=10)

        self.status_label = tk.Label(self.root, text="No video selected", bg=BG, fg=FG)
        self.status_label.pack(side=tk.BOTTOM, fill=tk.X, padx=10, pady=6)

    def _load_config(self):
        if os.path.exists(CONFIG_FILE):
            try:
                with open(CONFIG_FILE, 'r') as f:
                    cfg = json.load(f)
                boxes = cfg.get('boxes', {})
                for field in ROI_FIELDS:
                    if field in boxes:
                        vals = boxes[field]
                        if isinstance(vals, list) and len(vals) == 4:
                            self.rois[field] = [int(v) for v in vals]
                self.ocr_interval_var.set(float(cfg.get('ocr_seconds', 1.0)))
                self.cot_port_var.set(int(cfg.get('cot_port', 4242)))
                self.tak_port_var.set(int(cfg.get('tak_port', 12345)))
            except Exception as e:
                print(f"Failed to load config: {e}")

    def _save_config(self):
        cfg = {
            'ocr_seconds': str(self.ocr_interval_var.get()),
            'cot_port': int(self.cot_port_var.get()),
            'tak_port': int(self.tak_port_var.get()),
            'boxes': {f: self.rois.get(f, [0, 0, 0, 0]) for f in ROI_FIELDS}
        }
        with open(CONFIG_FILE, 'w') as f:
            json.dump(cfg, f, indent=4)

    def _init_ocr(self):
        use_gpu = paddle.device.is_compiled_with_cuda()

        BASE_DIR = getattr(sys, '_MEIPASS', os.path.abspath("."))
        MODEL_DIR = os.path.join(BASE_DIR, "models")
        try:
            self.ocr = PaddleOCR(
                det_model_dir=os.path.join(MODEL_DIR, "en_PP-OCRv3_det_infer"),
                rec_model_dir=os.path.join(MODEL_DIR, "en_PP-OCRv4_rec_infer"),
                rec_char_dict_path=os.path.join(MODEL_DIR, "dict.txt"),
                cls_model_dir=os.path.join(MODEL_DIR, "ch_ppocr_mobile_v2.0_cls_infer"),
                lang='en',
                use_gpu=use_gpu
            )

        except Exception as e:
            print(f"OCR init failed: {e}")

    def on_select_video(self):
        path = filedialog.askopenfilename(title='Select video', filetypes=[('Video files', '*.mp4 *.avi *.mkv *.mov')])
        if not path:
            return
        self.video_path = path
        self._open_capture()
        self.status_label.config(text=f"Selected: {os.path.basename(path)}")
        if not self.playing:
            self.playing = True
            self._start_reader()
            self._update_canvas()

    def _open_capture(self):
        if self.cap:
            self.cap.release()
        self.cap = cv2.VideoCapture(self.video_path)
        if not self.cap.isOpened():
            messagebox.showerror("Error", "Cannot open video")
            return
        self.fps = self.cap.get(cv2.CAP_PROP_FPS) or 25.0
        self.frame_delay_ms = int(1000 / self.fps)

    def _start_reader(self):
        if self.reader_thread and self.reader_thread.is_alive():
            self.reader_stop_event.set()
            self.reader_thread.join()
        self.reader_stop_event.clear()
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()

    def _reader_loop(self):
        while not self.reader_stop_event.is_set() and self.cap:
            ret, frame = self.cap.read()
            if not ret:
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                continue
            with self.frame_lock:
                self.latest_frame = frame
            time.sleep(1.0 / self.fps)

    def _update_canvas(self):
        with self.frame_lock:
            frame = None if self.latest_frame is None else self.latest_frame.copy()
        if frame is not None:
            disp = frame.copy()
            for field, box in self.rois.items():
                x, y, w, h = box
                if w > 0 and h > 0:
                    cv2.rectangle(disp, (x, y), (x + w, y + h), (0, 255, 0), 2)
            rgb = cv2.cvtColor(disp, cv2.COLOR_BGR2RGB)
            fh, fw = rgb.shape[:2]
            scale = min(self.canvas_w / fw, self.canvas_h / fh) * 0.95
            resized = cv2.resize(rgb, (int(fw * scale), int(fh * scale)))
            img = Image.fromarray(resized)
            self.canvas_imgtk = ImageTk.PhotoImage(img)
            self.canvas.delete("all")
            self.canvas.create_image(self.canvas_w//2, self.canvas_h//2, image=self.canvas_imgtk, anchor="center")
        if self.playing:
            self.root.after(self.frame_delay_ms, self._update_canvas)

    def seek_relative(self, seconds: int):
        if not self.cap:
            return
        pos = self.cap.get(cv2.CAP_PROP_POS_MSEC)
        self.cap.set(cv2.CAP_PROP_POS_MSEC, max(0, pos + seconds*1000))

    def on_select_rois(self):
        if not self.cap:
            messagebox.showwarning('No video', 'Select a video first')
            return
        ret, frame = self.cap.read()
        if not ret:
            return
        window = 'ROI Selection'
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        boxes = {}
        for field in ROI_FIELDS:
            disp = frame.copy()
            cv2.putText(disp, f"Select ROI for: {field}", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
            r = cv2.selectROI(window, disp, False, False)
            x, y, w, h = map(int, r)
            if w == 0 or h == 0:
                messagebox.showwarning('Invalid ROI', f'ROI for {field} must be selected.')
                cv2.destroyWindow(window)
                return
            boxes[field] = [x, y, w, h]
        cv2.destroyWindow(window)
        self.rois = boxes
        self._save_config()

    def start_capture(self):
        if not self.video_path:
            return
        if not any(v[2] > 0 and v[3] > 0 for v in self.rois.values()):
            return
        self._open_capture()
        self.ocr_stop_event.clear()
        self.ocr_thread = threading.Thread(target=self._ocr_loop, daemon=True)
        self.ocr_thread.start()
        self.status_label.config(text='Capture running')

    def stop_capture(self):
        self.ocr_stop_event.set()
        if self.ocr_thread:
            self.ocr_thread.join(timeout=1)
        self.status_label.config(text='Capture stopped')

    def _ocr_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        interval = float(self.ocr_interval_var.get())
        next_time = time.time()
        while not self.ocr_stop_event.is_set():
            now = time.time()
            if now < next_time:
                time.sleep(min(0.05, next_time-now))
                continue
            next_time = now + interval
            with self.frame_lock:
                frame_copy = None if self.latest_frame is None else self.latest_frame.copy()
            if frame_copy is None:
                continue

            results = {}
            for field in ROI_FIELDS:
                x,y,w,h = self.rois.get(field, [0,0,0,0])
                if w<=0 or h<=0:
                    results[field] = self.last_valid[field]
                    continue
                roi = frame_copy[y:y+h, x:x+w]
                try:
                    res = self.ocr.ocr(roi)
                    if res and res[0]:
                        text = " ".join([line[1][0] for line in res[0]])
                    else:
                        text = ""
                except:
                    text = ""

                if text:
                    self.last_valid[field] = text
                results[field] = self.last_valid[field]


            plane_lat, plane_lon = parse_latlon(results["Plane Location"])
            target_lat, target_lon = parse_latlon(results["Target Location"])

            # Parse values using original logic
            parsed = {}

            parsed["Plane Location Lat"] = plane_lat
            parsed["Plane Location Lon"] = plane_lon
            parsed["Target Location Lat"] = target_lat
            parsed["Target Location Lon"] = target_lon

            parsed["Angle"] = parse_number(results["Angle"])
            parsed["Altitude"] = parse_number(results["Altitude"])
            parsed["Time"] = parse_time(results["Time"])
            parsed["Heading"] = parse_number(results["Heading"])
            parsed["Target Altitude"] = parse_number(results["Target Altitude"])
            parsed["Slant"] = parse_number(results["Slant"])
            parsed["Elevation"] = parse_number(results["Elevation"])
            parsed["Azimuth"] = parse_number(results["Azimuth"])

            # Build and send CoT messages
            callsign = "EAGLE"
            target_uid = "TARGET"



            if plane_lat is not None and plane_lon is not None:
                plane_xml = build_plane_cot(plane_lat, plane_lon, callsign, target_uid)
                try:
                    sock.sendto(plane_xml.encode("utf-8"), (tak_host, cot_port))
                except Exception as e:
                    print(f"Send error (plane): {e}")
            else:
                print("Skipping plane CoT: invalid coordinates")

            if target_lat is not None and target_lon is not None:
                target_xml = build_target_cot(target_lat, target_lon, target_uid, callsign)
                try:
                    sock.sendto(target_xml.encode("utf-8"), (tak_host, cot_port))
                except Exception as e:
                    print(f"Send error (target): {e}")
            else:
                print("Skipping target CoT: invalid coordinates")


            # try:
            #     sock.sendto(plane_xml.encode("utf-8"), (tak_host, cot_port))
            #     sock.sendto(target_xml.encode("utf-8"), (tak_host, cot_port))
            # except Exception as e:
            #     print(f"Send error: {e}")

            os.system('cls' if os.name=='nt' else 'clear')
            for field in ROI_FIELDS:
                print(f"{field}: {parsed.get(field,'')}")
            print("Plane Location Lat :", parsed["Plane Location Lat"] ) 
            print("Plane Location Lon :", parsed["Plane Location Lon"] ) 
            print("Target Location Lat :", parsed["Target Location Lat"] ) 
            print("Target Location Lon :", parsed["Target Location Lon"] ) 

        sock.close()

if __name__ == '__main__':
    root = tk.Tk()
    app = OCRAppUI(root)
    root.mainloop()
