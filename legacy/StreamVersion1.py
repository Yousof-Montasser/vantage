import csv
import gc
import json
import math
import os
import tkinter as tk
from tkinter import messagebox
from datetime import datetime, timedelta
import pynmea2
import time
import traceback
import cv2
import threading
from queue import Queue
from paddleocr import PaddleOCR
import re
import socket
import logging
import paddle

#gc and tracemalloc

import sys
import os

#-----------------------------------------------------

# def resource_path(relative_path):
#     """Get absolute path to resource, works with PyInstaller _internal folder."""
#     base_path = getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(__file__)))

#     # Check if _internal exists (PyInstaller 5+ behavior)
#     internal_path = os.path.join(base_path, "_internal", relative_path)
#     if os.path.exists(internal_path):
#         return internal_path

#     return os.path.join(base_path, relative_path)

#-----------------------------------------------------

# Global variables
old_n = None
old_e = None
old_c_n = None
old_c_e = None
camera_rongs = 0
angle = 0.0

udp_url = 'udp://@<your-stream-ip>:9999?fifo_size=1000000'
ocr_seconds = 1
tak_host = "localhost"
tak_port = 12345
cot_port = 4242
location_ratio = 10  # in km

auto_restart_timer = 120

ocr = None

sock = None
selecting = None
bboxes = {'angle': [366, 91, 61, 33], 'camera_location': [1442, 58, 446, 33],
          'location': [27, 61, 456, 31]}
current_area_type = None
area_types = None
current_area_index = None
frame = None

restartFlag = True

user_home = os.path.expanduser("~")
config_file = user_home + "\\coordiante_last_config.json"

altitude = None
heading = None
target_alt = None
slant = None
elevation = None
azimuth = None

last_known_time = None  

logging.basicConfig(
    level=logging.WARNING,  # default level: WARNING and above will show
    format="%(asctime)s %(levelname)s: %(message)s"
)

logger = logging.getLogger(__name__)

logging.getLogger('ppocr').setLevel(logging.ERROR)    # hide DEBUG/WARNING from ppocr
logging.getLogger('paddleocr').setLevel(logging.ERROR) # (if present)
logging.getLogger('paddle').setLevel(logging.ERROR)    # (if paddle logs appear)

logging.getLogger().setLevel(logging.WARNING)


#HELPER FUNCTIONS
def _normalize_time_to_iso(time_arg):
    """
    Accept:
      - datetime -> return (iso_str, datetime_obj)
      - ISO string like "2025-08-18T12:00:00.000Z" -> return (iso_str_normalized, datetime_obj)
      - "HHMMSS" or "HH:MM:SS" -> combine with today's UTC date
    Returns:
      (iso_str_with_millis_Z, datetime_obj)
    """
    if isinstance(time_arg, datetime):
        t = time_arg.replace(microsecond=0)
        iso = t.isoformat() + ".000Z" if not t.isoformat().endswith(".000Z") else t.isoformat()
        # Ensure exactly ".000Z" ending (no timezone)
        iso = t.strftime("%Y-%m-%dT%H:%M:%S.000Z")
        return iso, t

    s = str(time_arg).strip()
    # If looks like full ISO with 'T' and ending Z, try to parse and reformat
    if "T" in s:
        # Normalize variants like "2025-08-18T12:00:00Z" or with milliseconds
        # Accept and produce "YYYY-MM-DDTHH:MM:SS.000Z"
        try:
            # Try parse with possible milliseconds
            if s.endswith("Z"):
                s_noz = s[:-1]
            else:
                s_noz = s
            # Try multiple parse patterns
            for fmt in ("%Y-%m-%dT%H:%M:%S.%f", "%Y-%m-%dT%H:%M:%S"):
                try:
                    t = datetime.strptime(s_noz, fmt)
                    t = t.replace(microsecond=0)
                    iso = t.strftime("%Y-%m-%dT%H:%M:%S.000Z")
                    return iso, t
                except Exception:
                    continue
        except Exception:
            pass
        # Fallback: use now
    # If HH:MM:SS or HHMMSS
    if ":" in s:
        try:
            dt_time = datetime.strptime(s, "%H:%M:%S").time()
            today = datetime.utcnow().date()
            t = datetime.combine(today, dt_time)
            iso = t.strftime("%Y-%m-%dT%H:%M:%S.000Z")
            return iso, t
        except Exception:
            pass
    # If 6-digit HHMMSS
    if len(s) == 6 and s.isdigit():
        try:
            dt_time = datetime.strptime(s, "%H%M%S").time()
            today = datetime.utcnow().date()
            t = datetime.combine(today, dt_time)
            iso = t.strftime("%Y-%m-%dT%H:%M:%S.000Z")
            return iso, t
        except Exception:
            pass

    # Fallback: use current UTC time truncated seconds
    t = datetime.utcnow().replace(microsecond=0)
    iso = t.strftime("%Y-%m-%dT%H:%M:%S.000Z")
    return iso, t

def build_plane_cot(plane_lat, plane_lon, callsign, time_utc_str, target_uid):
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
    time_iso, tdt = _normalize_time_to_iso(time_utc_str)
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

def build_target_cot(target_lat, target_lon, target_uid, plane_uid, time_utc_str):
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
    time_iso, tdt = _normalize_time_to_iso(time_utc_str)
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

def save_config(file_path):
    global udp_url, bboxes, auto_restart_timer, tak_host,ocr_seconds, tak_port, cot_port, location_ratio
    """
    Save the current global configuration to a JSON file.
    """
    try:
        config = {
            "udp_url": udp_url,
            "tak_host": tak_host,
            "ocr_seconds": float(ocr_seconds),
            "tak_port": tak_port,
            "cot_port": cot_port,
            "location_ratio": location_ratio,
            "boxes": bboxes,
            "restart_timer": auto_restart_timer
        }
        with open(file_path, "w") as f:
            json.dump(config, f, indent=4)
        print(f"Configuration saved to {file_path}")
    except Exception as e:
        print(f"Error saving configuration: {e}")

def load_config(file_path):
    """
    Load configuration from a JSON file and update global variables.
    """
    global udp_url, auto_restart_timer, tak_host, ocr_seconds, tak_port, cot_port, location_ratio, bboxes
    try:
        with open(file_path, "r") as f:
            config = json.load(f)
        udp_url = config.get("udp_url", udp_url)
        ocr_seconds = float(config.get("ocr_seconds",ocr_seconds))
        tak_host = config.get("tak_host", tak_host)
        tak_port = config.get("tak_port", tak_port)
        cot_port = config.get("cot_port", cot_port)
        location_ratio = config.get("location_ratio", location_ratio)
        bboxes = config.get("boxes", bboxes)
        auto_restart_timer = config.get("restart_timer", auto_restart_timer)
        print(f"Configuration loaded from {file_path}")
    except FileNotFoundError:
        print(f"No configuration file found. Using default settings.")
    except Exception as e:
        print(f"Error loading configuration: {e}")

def extract_number_from_res(res, allow_negative=False):
    """Extracts the first integer found from OCR result list."""
    if not res:
        return None

    pattern = r'-?\d+' if allow_negative else r'\d+'

    for det in res:
        try:
            if len(det) > 0:
                value_text = det[0][1][0] if isinstance(det[0], tuple) else det[1][0]
                value_text = value_text.replace("O", "0").replace("o", "0")
                match = re.search(pattern, value_text)
                if match:
                    return int(match.group(0))
        except Exception:
            continue
    return None


class AppLogic:
    def __init__(self):
        self.last_saved_time = None  # Track the last time data was saved


    def parse_dms(self, dms_str):
        """Parse degrees, minutes, seconds format."""
        parts = re.split('[°\'"]', dms_str)
        deg = float(parts[0])
        min = float(parts[1])
        sec = float(parts[2])
        direction = parts[3]

        decimal_degrees = deg + min / 60 + sec / 3600
        if direction in ['S', 'W']:
            decimal_degrees = -decimal_degrees

        return decimal_degrees

    def dms_to_decimal(self, dms):
        degrees, minutes, seconds, direction = map(
            lambda x: x.strip(), dms.replace("°", " ").replace("'", " ").replace("\"", " ").split()
        )
        decimal = float(degrees) + (float(minutes) / 60) + (float(seconds) / 3600)
        if direction in ['S', 'W']:
            decimal = -decimal
        return decimal

    def haversine(self, lat1, lon1, lat2, lon2):    # Calculate distance using the Haversine formula
        R = 6371  # Earth's radius in kilometers
        dlat = math.radians(lat2 - lat1)
        dlon = math.radians(lon2 - lon1)
        a = math.sin(dlat / 2) ** 2 + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(
            dlon / 2) ** 2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
        return R * c

    def decimal_to_dms(self, coord_text, default_direction):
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

    def text_to_coordinates(self, n_text, e_text):
        n_coord = self.decimal_to_dms(n_text[:-1], n_text[-1])
        e_coord = self.decimal_to_dms(e_text[:-1], e_text[-1])
        return n_coord, e_coord
    
    def ocr_worker(self, frame_queue):    # OCR Worker Thread Function
        while True:
            frame, bbox, area_type = frame_queue.get()
            if frame is None:
                break
            # print(f"Current Queue Size: {frame_queue.qsize()}")
            if frame.shape[0] > 0 and frame.shape[1] > 0:
                start_time = time.time()
                self.process_frame(frame, bbox, area_type)
                end_time = time.time()  # Record the end time
                processing_time = end_time - start_time
                # print(f"Frame processed in {processing_time:.4f} seconds")
            frame_queue.task_done()




    def process_frame(self, frame, bbox, area_type):
        global ocr, old_n, old_e, old_c_e, old_c_n, last_known_time, location_ratio, angle, udp_url, tak_host, ocr_seconds, tak_port, cot_port, location_ratio
        global altitude, heading, target_alt, slant, elevation, azimuth

        x, y, w, h = bbox
        selected_area = frame[y:y + h, x:x + w]
        try:
            result = ocr.ocr(selected_area)
            for res in result:
                try:
                    if area_type == 'time':
                        if len(res) > 0:
                            time_text = res[0][1][0]
                            try:
                                parsed_time = datetime.strptime(time_text.strip(), "%H:%M:%S")
                                today = datetime.utcnow().date()
                                last_known_time = datetime.combine(today, parsed_time.time())
                                # print(f"Time OCR parsed: {last_known_time}")
                            except Exception as e:
                                print(f"Failed to parse time: {e}")
                                if last_known_time:
                                    last_known_time += timedelta(seconds=1)
                                    print(f"Time incremented to: {last_known_time}")

                    elif area_type == 'altitude':
                        num = extract_number_from_res(res)
                        if num is not None:
                            altitude = num  # keep last valid
                            # print(f"altitude: {altitude}")
                        else:
                            print("Altitude OCR failed, keeping last value:", altitude)

                    elif area_type == 'target_alt':
                        num = extract_number_from_res(res)
                        if num is not None:
                            target_alt = num  # keep last valid
                            # print(f"target_alt: {target_alt}")
                        else:
                            print("target_alt OCR failed, keeping last value:", target_alt)

                    elif area_type == 'slant':
                        num = extract_number_from_res(res)
                        if num is not None:
                            slant = num  # keep last valid
                            # print(f"slant: {slant}")
                        else:
                            print("slant OCR failed, keeping last value:", slant)

                    elif area_type == 'heading':
                        num = extract_number_from_res(res)
                        if num is not None:
                            heading = num  # keep last valid
                            # print(f"heading: {heading}")
                        else:
                            print("heading OCR failed, keeping last value:", heading)

                    elif area_type == 'elevation':
                        # print("\n[DEBUG] Raw OCR output for elevation:", res)
                        num = extract_number_from_res(res, allow_negative=True)
                        if num is not None:
                            elevation = num  # keep last valid
                            # print(f"elevation: {elevation}")
                        else:
                            print("elevation OCR failed, keeping last value:", elevation)

                    elif area_type == 'azimuth':
                        # print("\n[DEBUG] Raw OCR output for azimuth:", res)
                        num = extract_number_from_res(res, allow_negative=True)
                        if num is not None:
                            azimuth = num  # keep last valid
                            # print(f"azimuth: {azimuth}")
                        else:
                            print("azimuth OCR failed, keeping last value:", azimuth)

                    elif area_type in ['camera_location']:
                        n = None
                        e = None
                        if len(res) >= 2:
                            n, e = self.text_to_coordinates(res[0][1][0], res[1][1][0])

                        elif len(res) == 1:
                            if 'N' in res[0][1][0] or 'S' in res[0][1][0]:
                                split_char = 'S' if 'S' in res[0][1][0] else 'N'
                            else:
                                continue

                            rr = res[0][1][0].split(split_char)
                            n_text = rr[0] + split_char
                            e_text = rr[1]

                            n, e = self.text_to_coordinates(n_text, e_text)
                        else:
                            continue

                        if old_c_n is not None and old_c_e is not None:
                            if self.haversine(self.dms_to_decimal(n), self.dms_to_decimal(e), old_c_n,
                                              old_c_e) > location_ratio:
                                print("********************************DISTANCE LIMIT CONDITION ***********************************"
                                      + str(
                                    self.haversine(self.dms_to_decimal(n), self.dms_to_decimal(e), old_c_n, old_c_e)))
                                # old_c_e = None
                                # old_c_n = None
                                continue

                        old_c_e = self.dms_to_decimal(e)
                        old_c_n = self.dms_to_decimal(n)

                    elif area_type in ['angle']:
                        # print(f"{area_type}: {res[0][1][0]}")
                        angle = float(res[0][1][0])

                    if area_type in ['location']:
                        n = None
                        e = None
                        if len(res) >= 2:
                            n, e = self.text_to_coordinates(res[0][1][0], res[1][1][0])

                        elif len(res) == 1:
                            if 'N' in res[0][1][0] or 'S' in res[0][1][0]:
                                split_char = 'S' if 'S' in res[0][1][0] else 'N'
                            else:
                                continue
                            rr = res[0][1][0].split(split_char)
                            n_text = rr[0] + split_char
                            e_text = rr[1]

                            n, e = self.text_to_coordinates(n_text, e_text)

                        else:
                            continue
    

                        if old_n is not None and old_e is not None:
                            movement = self.haversine(self.dms_to_decimal(n), self.dms_to_decimal(e), old_n, old_e)
                            if movement > location_ratio:
                                print("Significant location change")

                        old_e = self.dms_to_decimal(e)
                        old_n = self.dms_to_decimal(n)

                        callsign = "EAGLE"
                        target_uid = "CAMERA"

                        # Print all available variables until now from old_c_n, old_c_e, altitude, callsign, last_known_time, target_uid

                        print("DEBUG VALUES CHECK:")
                        print("n",n, "e",e)
                        for var_name, var_value in [
                            ("old_c_n", old_c_n),
                            ("old_c_e", old_c_e),
                        ]:
                            print(f"  {var_name} = {var_value!r} (type: {type(var_value)})")
                        print("(res[0][1][0], res[1][1][0] : ", (res[0][1][0], res[1][1][0]))
                        print("last_known_time :", last_known_time)



                        try:
                            if None not in (old_c_n, old_c_e, last_known_time,
                                            old_n, old_e):

                                plane_cot_xml = build_plane_cot(old_n, old_e, callsign, last_known_time, target_uid)
                                target_cot_xml = build_target_cot(old_c_n, old_c_e, target_uid, callsign, last_known_time)

                                # print(f"DEBUG -> old_c_n={old_c_n:.7f}, old_c_e={old_c_e:.7f}")

                                
                                sock.sendto(plane_cot_xml.encode("utf-8") , (tak_host, cot_port))
                                sock.sendto(target_cot_xml.encode("utf-8") , (tak_host, cot_port))
                                # Send plane_cot_xml to WinTAK
                                # Send target_cot_xml to WinTAK
                            else:
                                print("Skipping iteration: Missing one or more required values.")

                        except Exception as e:
                            print(f"Error building CoT messages: {e}")


                    else:
                        if res is None:
                            pass
                        elif len(res) > 0:
                            pass
                        else:
                            pass
                    


                except Exception as e:
                    print(f"Error processing OCR result: {e}")
                    traceback.print_exc()  # This will print the stack trace

        except Exception as e:
            print(f"Error processing frame: {e}")
            traceback.print_exc()  # This will print the stack trace

    def select_roi(self, event, x, y, flags, param):
        global bboxes, selecting, current_area_type, area_types, current_area_index
        if event == cv2.EVENT_LBUTTONDOWN and current_area_index >= len(area_types):
            current_area_index = 0
            bboxes = {}
            current_area_type = area_types[current_area_index]
            cv2.putText(frame, f"Select area for {current_area_type}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1,
                        (0, 255, 0),
                        2)

            if current_area_type in bboxes and bboxes[current_area_type][2] > 0 and bboxes[current_area_type][3] > 0:
                bbox = bboxes[current_area_type]
                cv2.rectangle(frame, (bbox[0], bbox[1]), (bbox[0] + bbox[2], bbox[1] + bbox[3]), (0, 255, 0), 2)

                if not selecting:
                    current_area_index += 1

        if event == cv2.EVENT_LBUTTONDOWN:
            bboxes[current_area_type] = [x, y, 0, 0]
            selecting = True
        elif event == cv2.EVENT_MOUSEMOVE and selecting:
            bboxes[current_area_type][2] = x - bboxes[current_area_type][0]
            bboxes[current_area_type][3] = y - bboxes[current_area_type][1]
        elif event == cv2.EVENT_LBUTTONUP:
            bboxes[current_area_type][2] = x - bboxes[current_area_type][0]
            bboxes[current_area_type][3] = y - bboxes[current_area_type][1]
            selecting = False

    stop_flag = False

    def stop(self):
        self.stop_flag = True

    def main_method(self, n_udp_url, n_tak_host, n_tak_port, n_cot_port, n_ocr_seconds,
                    n_location_ratio):
        global ocr, sock, selecting, bboxes, current_area_type, area_types, current_area_index, frame, \
            udp_url,ocr_seconds, tak_host, tak_port, cot_port, location_ratio, old_e, old_n, old_c_n, old_c_e
        udp_url = n_udp_url
        tak_host = n_tak_host
        ocr_seconds = n_ocr_seconds
        tak_port = int(n_tak_port)
        cot_port = int(n_cot_port)
        old_n = None
        old_e = None
        old_c_n = None
        old_c_e = None
        use_gpu = paddle.device.is_compiled_with_cuda()


        BASE_DIR = getattr(sys, '_MEIPASS', os.path.abspath("."))
        MODEL_DIR = os.path.join(BASE_DIR, "models")

        ocr = PaddleOCR(
            det_model_dir=os.path.join(MODEL_DIR, "en_PP-OCRv3_det_infer"),
            rec_model_dir=os.path.join(MODEL_DIR, "en_PP-OCRv4_rec_infer"),
            rec_char_dict_path=os.path.join(MODEL_DIR, "dict.txt"),
            cls_model_dir=os.path.join(MODEL_DIR, "ch_ppocr_mobile_v2.0_cls_infer"),
            lang='en',
            use_gpu=use_gpu
        )

        print("GPU available:", paddle.device.is_compiled_with_cuda())

        print("******************************************************",f"Using GPU: {use_gpu}","******************************************************")
        

        location_ratio = float(n_location_ratio)

        # Initialize socket for sending NMEA
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        cap = cv2.VideoCapture(udp_url)
        fps = cap.get(cv2.CAP_PROP_FPS)
        frame_interval = int(float(ocr_seconds) * fps)  # Process every second of video
        # ROI selection setup
        selecting = False

        current_area_type = None
        area_types = ['location', 'angle', 'camera_location', 'time', 'altitude', 'heading', 'target_alt', 'slant', 'elevation', 'azimuth']
        current_area_index = 0
        cv2.namedWindow('Video')
        cv2.setMouseCallback('Video', self.select_roi)
        # Frame processing queue and thread
        frame_queue = Queue()
        ocr_thread = threading.Thread(target=self.ocr_worker, args=(frame_queue,), name="ocr_thread")
        ocr_thread.start()
        frame_count = 0
        while cap.isOpened():
            if self.stop_flag:
                break
            ret, frame = cap.read()
            if not ret:
                continue

            frame_count += 1

            # Select areas for different purposes
            if current_area_index < len(area_types):
                current_area_type = area_types[current_area_index]
                cv2.putText(frame, f"Select area for {current_area_type}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1,
                            (0, 255, 0),
                            2)

                if current_area_type in bboxes and bboxes[current_area_type][2] > 0 and bboxes[current_area_type][
                    3] > 0:
                    bbox = bboxes[current_area_type]
                    cv2.rectangle(frame, (bbox[0], bbox[1]), (bbox[0] + bbox[2], bbox[1] + bbox[3]), (0, 255, 0), 2)

                    if not selecting:
                        current_area_index += 1
            else:
                for area_type, bbox in bboxes.items():
                    if bbox[2] > 0 and bbox[3] > 0 and frame_count % frame_interval == 0:
                        frame_count = 0
                        if frame.shape[0] > 0 and frame.shape[1] > 0:
                            frame_queue.put((frame.copy(), bbox, area_type))

                        else:
                            print("Skipping frame with invalid dimensions.")

                    cv2.rectangle(frame, (bbox[0], bbox[1]), (bbox[0] + bbox[2], bbox[1] + bbox[3]), (0, 255, 0), 2)
                    # cv2.putText(frame, area_type, (bbox[0], bbox[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)

            cv2.imshow('Video', frame)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        # Clean up
        cap.release()
        sock.close()
        frame_queue.put((None, None, None))  # Signal worker thread to exit
        ocr_thread.join()
        cv2.destroyAllWindows()


app_logic = None


def start_program():
    global restartFlag, app_logic, config_file, auto_restart_timer
    app_logic = AppLogic()
    restartFlag = True
    auto_restart_timer = restartTimer_entry.get()
    thread = threading.Thread(
        target=app_logic.main_method,
        args=(
            udp_url_entry.get(), tak_host_entry.get(), tak_port_entry.get(), cot_port_entry.get(),ocr_seconds_entry.get(), location_ratio_entry.get()),
        name="app8_thread"
    )
    thread.start()
    root.after(int(auto_restart_timer) * 1000, check_thread_status)


def check_thread_status():
    global restartFlag, ocr
    if restartFlag:
        stop_program()
        ocr = None
        gc.collect()
        start_program()


# Function to stop the program
def stop_program():
    global restartFlag, app_logic, config_file , old_e , old_n, old_c_n, old_c_e
    old_n = None
    old_e = None
    old_c_n = None
    old_c_e = None
    save_config(config_file)
    restartFlag = False
    if app_logic is not None:
        app_logic.stop()
    for thread in threading.enumerate():
        if thread.name == "app8_thread" or thread.name == "ocr_thread":
            try:
                thread.join()
            except Exception as e:
                print(f"Error stopping thread: {e}")
    app_logic = None


# Function to clean up on app close
def on_closing():
    global app_logic, config_file
    save_config(config_file)
    if messagebox.askokcancel("Quit", "Do you want to quit?"):
        if app_logic is not None:
            app_logic.stop()
        for thread in threading.enumerate():
            if thread.name == "app8_thread":
                try:
                    thread.join()
                except Exception as e:
                    print(f"Error stopping thread: {e}")

        root.destroy()


load_config(config_file)

# Create main window
root = tk.Tk()
root.title("Video Capture Setup")
root.geometry("400x500")
root.config(bg="#2e2e2e")  # Dark background color

# Define font styles
font = ("Arial", 10)
label_font = ("Arial", 12, "bold")

# Create and place labels and input fields
udp_url_label = tk.Label(root, text="UDP URL:", fg="white", bg="#2e2e2e", font=label_font)
udp_url_label.grid(row=0, column=0, sticky="w", padx=10, pady=5)
udp_url_entry = tk.Entry(root, font=font, bg="#3a3a3a", fg="white", insertbackground="white")
udp_url_entry.insert(0, udp_url)
udp_url_entry.grid(row=0, column=1, padx=15, pady=5)

tak_host_label = tk.Label(root, text="TAK Host:", fg="white", bg="#2e2e2e", font=label_font)
tak_host_label.grid(row=1, column=0, sticky="w", padx=10, pady=5)
tak_host_entry = tk.Entry(root, font=font, bg="#3a3a3a", fg="white", insertbackground="white")
tak_host_entry.insert(0, tak_host)
tak_host_entry.grid(row=1, column=1, padx=15, pady=5)


tak_port_label = tk.Label(root, text="TAK Port:", fg="white", bg="#2e2e2e", font=label_font)
tak_port_label.grid(row=2, column=0, sticky="w", padx=10, pady=5)
tak_port_entry = tk.Entry(root, font=font, bg="#3a3a3a", fg="white", insertbackground="white")
tak_port_entry.insert(0, tak_port)
tak_port_entry.grid(row=2, column=1, padx=15, pady=5)

cot_port_label = tk.Label(root, text="COT Port:", fg="white", bg="#2e2e2e", font=label_font)
cot_port_label.grid(row=3, column=0, sticky="w", padx=10, pady=5)
cot_port_entry = tk.Entry(root, font=font, bg="#3a3a3a", fg="white", insertbackground="white")
cot_port_entry.insert(0, cot_port)
cot_port_entry.grid(row=3, column=1, padx=15, pady=5)


location_ratio_label = tk.Label(root, text="Location Ratio (km):", fg="white", bg="#2e2e2e", font=label_font)
location_ratio_label.grid(row=8, column=0, sticky="w", padx=10, pady=5)
location_ratio_entry = tk.Entry(root, font=font, bg="#3a3a3a", fg="white", insertbackground="white")
location_ratio_entry.insert(0, location_ratio)
location_ratio_entry.grid(row=8, column=1, padx=15, pady=5)



ocr_seconds_label = tk.Label(root,text="Ocr Time:", fg="white",bg="#2e2e2e",font=label_font)
ocr_seconds_label.grid(row=9, column=0, sticky="w", padx=10,pady=5)
ocr_seconds_entry = tk.Entry(root, font=font, bg="#3a3a3a",fg="white", insertbackground="white")
ocr_seconds_entry.insert(0, ocr_seconds)
ocr_seconds_entry.grid(row=9, column=1, padx=15, pady=5)


restartTimer_label = tk.Label(root, text="restart timer(sec):", fg="white", bg="#2e2e2e", font=label_font)
restartTimer_label.grid(row=10, column=0, sticky="w", padx=10, pady=5)
restartTimer_entry = tk.Entry(root, font=font, bg="#3a3a3a", fg="white", insertbackground="white")
restartTimer_entry.insert(0, auto_restart_timer)
restartTimer_entry.grid(row=10, column=1, padx=15, pady=5)

# Create Start and Stop buttons
start_button = tk.Button(root, text="Start Capture", font=("Arial", 12), fg="white", bg="#4CAF50",
                         command=start_program)
start_button.grid(row=11, column=0, columnspan=2, pady=20)

stop_button = tk.Button(root, text="Stop Capture", font=("Arial", 12), fg="white", bg="#f44336",
                        command=stop_program)
stop_button.grid(row=12, column=0, columnspan=2, pady=10)

root.protocol("WM_DELETE_WINDOW", on_closing)

# Run the Tkinter event loop
root.mainloop()
