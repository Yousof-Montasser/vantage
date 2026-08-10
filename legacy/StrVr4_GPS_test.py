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

# Import coordinate parser for improved DMS parsing
from coordinate_parser import clean_coordinate_text, parse_dms_to_decimal, format_dms

#gc and tracemalloc

import sys
import os


#----------------------------------------------------------------------------------------------------------

from collections import deque


class LocationPredictor:
    """
    Replaces the old CoordinateStabilizer with a full prediction/validation pipeline.

    How it works
    ------------
    1.  Every *accepted* (lat, lon, timestamp) triple is pushed onto a fixed-size
        history ring-buffer.
    2.  On each new OCR read we:
        a)  Compute the distance from the last accepted point.  If it exceeds
            max_speed * elapsed_time the read is an immediate hard reject.
        b)  Estimate an "expected" position by extrapolating the recent velocity
            trend forward by dt.  If the OCR read is farther from that expected
            position than the current *adaptive* tolerance window, it is a soft
            reject (suspicious pace / direction change).
        c)  Accepted reads are stored; rejected reads trigger an *interpolated*
            position so the icon still moves smoothly instead of freezing.
    3.  The adaptive tolerance starts tight and widens with each consecutive
        rejection (the drone might have genuinely changed course).  It snaps
        back to the baseline after a confirmed good read.

    Parameters
    ----------
    max_speed_mps : float
        Absolute maximum speed in m/s.  Any single-step jump exceeding
        max_speed * dt is rejected outright regardless of trend.
        Typical values: ~45 m/s fixed-wing, ~20 m/s multirotor.
    history_len : int
        How many accepted samples to keep for velocity estimation.
    base_tolerance_m : float
        Starting radius (metres) around the predicted position inside which
        a read is considered "on-trend".
    tolerance_scale_per_reject : float
        Multiplier applied to the tolerance for each consecutive rejection.
        E.g. 1.8 means after 2 rejects the window is base * 1.8^2.
    max_tolerance_scale : float
        Cap on how wide the window can grow (prevents infinite drift).
    name : str
        Label printed in filter log messages.
    """

    def __init__(self,
                 max_speed_mps: float = 200.0,
                 history_len: int = 6,
                 base_tolerance_m: float = 80.0,
                 tolerance_scale_per_reject: float = 1.8,
                 max_tolerance_scale: float = 8.0,
                 bootstrap_confirm_n: int = 3,
                 max_interpolation_age_s: float = 10.0,
                 name: str = ""):
        self.max_speed_mps = max_speed_mps
        self.base_tolerance_m = base_tolerance_m
        self.tol_scale_per_reject = tolerance_scale_per_reject
        self.max_tol_scale = max_tolerance_scale
        self.name = name

        # How many mutually-consistent reads are required before we lock in
        # the anchor.  Until confirmed, update() returns None so nothing is
        # sent downstream.
        self.bootstrap_confirm_n = bootstrap_confirm_n

        # If we have been rejecting / interpolating for longer than this many
        # seconds, force-accept the next read.  A stale interpolated position
        # that is minutes old is worse than a possibly-noisy fresh read.
        self.max_interpolation_age_s = max_interpolation_age_s

        # --- Bootstrap confirmation buffer ---
        # Candidate reads collected before the anchor is locked.
        self._bootstrap_candidates = []   # list of (lat, lon, timestamp)
        self._anchor_locked = False       # True once bootstrap is confirmed

        # Ring buffer of (lat, lon, timestamp_epoch) — only accepted reads
        self.history = deque(maxlen=history_len)

        # Consecutive-rejection counter drives adaptive tolerance
        self.consecutive_rejects = 0

        # Last position we actually *emitted* (may be interpolated)
        self.last_emitted = None          # (lat, lon)
        self.last_emitted_time = None     # epoch float

    # ------------------------------------------------------------------
    # Static geometry helpers
    # ------------------------------------------------------------------
    @staticmethod
    def haversine_m(lat1, lon1, lat2, lon2) -> float:
        """Great-circle distance in metres between two WGS-84 points."""
        R = 6_371_000.0
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlam = math.radians(lon2 - lon1)
        a = math.sin(dphi / 2) ** 2 + (
            math.cos(phi1) * math.cos(phi2) * math.sin(dlam / 2) ** 2
        )
        return 2.0 * R * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))

    @staticmethod
    def _offset_latlon(lat, lon, d_north_m, d_east_m):
        """
        Move a point by d_north_m metres north and d_east_m metres east.
        Returns new (lat, lon).
        """
        R = 6_371_000.0
        d_lat = math.degrees(d_north_m / R)
        d_lon = math.degrees(d_east_m / (R * math.cos(math.radians(lat))))
        return lat + d_lat, lon + d_lon

    # ------------------------------------------------------------------
    # Velocity / prediction helpers (all internal)
    # ------------------------------------------------------------------
    def _velocity_vector(self):
        """
        Returns (v_north_mps, v_east_mps) estimated from the last two
        accepted samples, or (0, 0) if not enough history.
        """
        if len(self.history) < 2:
            return 0.0, 0.0

        lat1, lon1, t1 = self.history[-2]
        lat2, lon2, t2 = self.history[-1]
        dt = t2 - t1
        if dt <= 0:
            return 0.0, 0.0

        # Decompose displacement into N/E components (small-angle, metres)
        R = 6_371_000.0
        d_north = math.radians(lat2 - lat1) * R
        d_east = math.radians(lon2 - lon1) * R * math.cos(math.radians((lat1 + lat2) / 2))
        return d_north / dt, d_east / dt

    def _predict_position(self, dt: float):
        """
        Extrapolate the expected position dt seconds into the future from
        the last accepted sample using the current velocity vector.
        Returns (lat, lon) or None if no history.
        """
        if not self.history:
            return None
        lat, lon, _ = self.history[-1]
        v_n, v_e = self._velocity_vector()
        return self._offset_latlon(lat, lon, v_n * dt, v_e * dt)

    # ------------------------------------------------------------------
    # Current adaptive tolerance
    # ------------------------------------------------------------------
    def _current_tolerance(self) -> float:
        scale = self.tol_scale_per_reject ** self.consecutive_rejects
        scale = min(scale, self.max_tol_scale)
        return self.base_tolerance_m * scale

    # ------------------------------------------------------------------
    # Main entry point
    # ------------------------------------------------------------------
    def update(self, lat: float, lon: float, timestamp: float = None):
        """
        Feed a new OCR-read (lat, lon).  Returns the (lat, lon) that should
        actually be *used* — either the accepted read, or an interpolated
        position if the read was rejected.

        Returns None during the bootstrap confirmation phase (not enough
        consistent reads yet to trust any position).

        Parameters
        ----------
        lat, lon : float
            The coordinate parsed from OCR.
        timestamp : float or None
            Epoch seconds.  If None, time.time() is used.

        Returns
        -------
        (lat, lon) or None
        """
        if timestamp is None:
            timestamp = time.time()

        # ============================================================
        # PHASE 1 — BOOTSTRAP CONFIRMATION
        # Collect bootstrap_confirm_n mutually-consistent reads before
        # locking in the anchor.  "Consistent" = each read is reachable
        # from the previous one at ≤ max_speed.
        # ============================================================
        if not self._anchor_locked:
            candidates = self._bootstrap_candidates

            if not candidates:
                # Very first read ever — just store it, emit nothing yet.
                candidates.append((lat, lon, timestamp))
                print(f"[{self.name}] BOOTSTRAP  | candidate 1/{self.bootstrap_confirm_n} "
                      f"lat={lat:.7f} lon={lon:.7f}")
                return None

            # Check consistency with the previous candidate
            prev_lat, prev_lon, prev_t = candidates[-1]
            dt = timestamp - prev_t
            if dt <= 0:
                dt = 0.001
            dist = self.haversine_m(prev_lat, prev_lon, lat, lon)
            max_possible = self.max_speed_mps * dt

            if dist <= max_possible:
                # Consistent — add to confirmation chain
                candidates.append((lat, lon, timestamp))
                print(f"[{self.name}] BOOTSTRAP  | candidate {len(candidates)}/{self.bootstrap_confirm_n} "
                      f"lat={lat:.7f} lon={lon:.7f} (Δ={dist:.1f} m OK)")

                if len(candidates) >= self.bootstrap_confirm_n:
                    # --- ANCHOR LOCKED ---
                    # Push all confirmed candidates into history
                    for c in candidates:
                        self.history.append(c)
                    self._anchor_locked = True
                    self._bootstrap_candidates = []   # free memory
                    self.consecutive_rejects = 0
                    self.last_emitted = (lat, lon)
                    self.last_emitted_time = timestamp
                    print(f"[{self.name}] ANCHOR LOCKED after {len(candidates)} consistent reads "
                          f"| lat={lat:.7f} lon={lon:.7f}")
                    return lat, lon
                else:
                    return None   # still accumulating, don't emit
            else:
                # Inconsistent — this read doesn't match the chain.
                # Reset: start over with THIS read as the new first candidate.
                print(f"[{self.name}] BOOTSTRAP RESET | Δ={dist:.1f} m vs max {max_possible:.1f} m "
                      f"| restarting confirmation")
                self._bootstrap_candidates = [(lat, lon, timestamp)]
                return None

        # ============================================================
        # PHASE 2 — NORMAL OPERATION (anchor is locked)
        # ============================================================

        last_lat, last_lon, last_t = self.history[-1]
        dt = timestamp - last_t
        if dt <= 0:
            dt = 0.001  # avoid div-by-zero; treat as near-instant

        # --- FORCED ACCEPT: interpolation is too stale ---
        # If we've been rejecting long enough that any interpolated position
        # is older than max_interpolation_age_s, accept this read regardless.
        # A fresh (possibly noisy) read is better than a position that is
        # minutes behind reality.
        if (self.consecutive_rejects > 0
                and self.last_emitted_time is not None
                and (timestamp - last_t) > self.max_interpolation_age_s):
            self.history.append((lat, lon, timestamp))
            self.consecutive_rejects = 0
            self.last_emitted = (lat, lon)
            self.last_emitted_time = timestamp
            print(
                f"[{self.name}] FORCE ACCEPT | interpolation was {timestamp - last_t:.1f} s stale "
                f"(max {self.max_interpolation_age_s:.1f} s) | lat={lat:.7f} lon={lon:.7f}"
            )
            return lat, lon

        # --- HARD REJECT: exceeds absolute max-speed envelope ---
        dist = self.haversine_m(last_lat, last_lon, lat, lon)
        max_possible = self.max_speed_mps * dt
        if dist > max_possible:
            self.consecutive_rejects += 1
            interp = self._interpolate(timestamp)
            print(
                f"[{self.name}] HARD REJECT | Δ={dist:.1f} m in {dt:.2f} s "
                f"(max {max_possible:.1f} m) | rejects={self.consecutive_rejects} "
                f"| emitting interpolated"
            )
            self.last_emitted = interp
            self.last_emitted_time = timestamp
            return interp

        # --- SOFT REJECT: on-trend prediction check ---
        predicted = self._predict_position(dt)
        if predicted is not None:
            pred_lat, pred_lon = predicted
            dist_from_pred = self.haversine_m(pred_lat, pred_lon, lat, lon)
            tolerance = self._current_tolerance()

            if dist_from_pred > tolerance:
                self.consecutive_rejects += 1
                interp = self._interpolate(timestamp)
                print(
                    f"[{self.name}] SOFT REJECT | {dist_from_pred:.1f} m from predicted "
                    f"(tol={tolerance:.1f} m) | rejects={self.consecutive_rejects} "
                    f"| emitting interpolated"
                )
                self.last_emitted = interp
                self.last_emitted_time = timestamp
                return interp

        # --- ACCEPT ---
        self.history.append((lat, lon, timestamp))
        self.consecutive_rejects = 0          # reset adaptive window
        self.last_emitted = (lat, lon)
        self.last_emitted_time = timestamp
        if dist > 1.0:                        # only log if moved meaningfully
            print(
                f"[{self.name}] ACCEPT      | Δ={dist:.1f} m in {dt:.2f} s "
                f"({dist/dt:.1f} m/s)"
            )
        return lat, lon

    # ------------------------------------------------------------------
    # Interpolation: extrapolate from trend when we reject
    # ------------------------------------------------------------------
    def _interpolate(self, timestamp: float):
        """
        Extrapolate from the last *accepted* position using the velocity
        trend.  This keeps the icon moving smoothly during bad-OCR stretches
        instead of freezing on the last good read.
        """
        if not self.history:
            return (0.0, 0.0)  # shouldn't happen

        lat, lon, t_last = self.history[-1]
        dt = timestamp - t_last
        v_n, v_e = self._velocity_vector()

        # Cap the extrapolated distance at 2 × max_speed * dt to prevent
        # runaway drift if velocity estimate itself is wrong.
        extrap_dist = math.sqrt(v_n ** 2 + v_e ** 2) * dt
        max_extrap = 2.0 * self.max_speed_mps * dt
        if extrap_dist > max_extrap and extrap_dist > 0:
            scale = max_extrap / extrap_dist
            v_n *= scale
            v_e *= scale

        return self._offset_latlon(lat, lon, v_n * dt, v_e * dt)


#----------------------------------------------------------------------------------------------------------


class NumericValidator:
    """
    Simple hold-last-good validator for scalar OCR fields (altitude, heading,
    slant, elevation, azimuth).

    Rules
    -----
    * Keeps the last accepted value; on rejection returns that value so
      downstream always has something usable.
    * Optional min/max bounds — anything outside is rejected.
    * Optional max-change-per-second rate limit so a single bad OCR read
      cannot flip altitude by thousands of feet in one tick.
    """

    def __init__(self, name: str,
                 min_val: float = None,
                 max_val: float = None,
                 max_change_per_sec: float = None):
        self.name = name
        self.min_val = min_val
        self.max_val = max_val
        self.max_change_per_sec = max_change_per_sec

        self.last_value = None
        self.last_time = None

    def update(self, value: float, timestamp: float = None) -> float:
        """
        Validate and return the value to use.  Returns None only if we have
        never seen a valid value at all.
        """
        if timestamp is None:
            timestamp = time.time()

        if value is None:
            return self.last_value

        # --- Bounds check ---
        if self.min_val is not None and value < self.min_val:
            print(f"[{self.name}] REJECT bounds | {value} < {self.min_val}")
            return self.last_value
        if self.max_val is not None and value > self.max_val:
            print(f"[{self.name}] REJECT bounds | {value} > {self.max_val}")
            return self.last_value

        # --- Rate-of-change check ---
        if (self.max_change_per_sec is not None
                and self.last_value is not None
                and self.last_time is not None):
            dt = timestamp - self.last_time
            if dt > 0:
                change_rate = abs(value - self.last_value) / dt
                if change_rate > self.max_change_per_sec:
                    print(
                        f"[{self.name}] REJECT rate | Δ={abs(value - self.last_value):.1f} "
                        f"in {dt:.2f} s ({change_rate:.1f}/s, max {self.max_change_per_sec}/s)"
                    )
                    return self.last_value

        # --- Accept ---
        self.last_value = value
        self.last_time = timestamp
        return value


#----------------------------------------------------------------------------------------------------------


#-----------------------------------------------------

def resource_path(relative_path):
    """Get absolute path to resource, works with PyInstaller _internal folder."""
    base_path = getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(__file__)))

    # Check if _internal exists (PyInstaller 5+ behavior)
    internal_path = os.path.join(base_path, "_internal", relative_path)
    if os.path.exists(internal_path):
        return internal_path

    return os.path.join(base_path, relative_path)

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

plane_max_speed_mps = 200.0  # configurable at runtime; default suits a jet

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
config_file = os.path.join(user_home, "coordiante_last_config.json")

altitude = None
heading = None
target_alt = None
slant = None
elevation = None
azimuth = None

last_known_time = None

nmea_mode = False        # When True: send plane position as NMEA instead of CoT XML
nmea_port = 12346        # UDP port for NMEA sentences (WinTAK GPS input)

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

# ---------------------------------------------------------------------------
# NMEA helpers (used when nmea_mode is True)
# ---------------------------------------------------------------------------
def _nmea_checksum(sentence: str) -> str:
    """XOR checksum over all characters between $ and * (exclusive)."""
    c = 0
    for ch in sentence:
        c ^= ord(ch)
    return f"{c:02X}"

def _to_nmea_lat(lat: float):
    direction = "N" if lat >= 0 else "S"
    lat = abs(lat)
    degrees = int(lat)
    minutes = (lat - degrees) * 60
    return f"{degrees:02d}{minutes:06.3f}", direction

def _to_nmea_lon(lon: float):
    direction = "E" if lon >= 0 else "W"
    lon = abs(lon)
    degrees = int(lon)
    minutes = (lon - degrees) * 60
    return f"{degrees:03d}{minutes:06.3f}", direction

def build_nmea_rmc(lat: float, lon: float, speed_knots: float = 0.0, course: float = 0.0) -> str:
    """Build a GPRMC sentence for the given position."""
    lat_str, lat_dir = _to_nmea_lat(lat)
    lon_str, lon_dir = _to_nmea_lon(lon)
    now = datetime.utcnow()
    time_str = now.strftime("%H%M%S")
    date_str = now.strftime("%d%m%y")
    body = (
        f"GPRMC,{time_str},A,"
        f"{lat_str},{lat_dir},"
        f"{lon_str},{lon_dir},"
        f"{speed_knots:.1f},{course:.1f},"
        f"{date_str},0.0,E"
    )
    return f"${body}*{_nmea_checksum(body)}\r\n"

def build_nmea_gga(lat: float, lon: float, alt_m: float = 10.0) -> str:
    """Build a GPGGA sentence for the given position."""
    lat_str, lat_dir = _to_nmea_lat(lat)
    lon_str, lon_dir = _to_nmea_lon(lon)
    time_str = datetime.utcnow().strftime("%H%M%S")
    body = (
        f"GPGGA,{time_str},"
        f"{lat_str},{lat_dir},"
        f"{lon_str},{lon_dir},"
        f"1,08,0.9,{alt_m:.1f},M,0.0,M,,"
    )
    return f"${body}*{_nmea_checksum(body)}\r\n"
# ---------------------------------------------------------------------------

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

def feet_to_meters(feet):
    """Convert feet to meters."""
    if feet is None:
        return 0.0
    return float(feet) * 0.3048

def build_plane_cot(plane_lat, plane_lon, plane_alt, callsign, time_utc_str, target_uid):
    """
    Build plane CoT XML matching the provided ground-truth format.
    Parameters:
      - plane_lat, plane_lon: floats
      - plane_alt: float (hae in meters)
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
    <point lat="{plane_lat:.7f}" lon="{plane_lon:.7f}" hae="{plane_alt:.1f}" ce="5.0" le="5.0"/>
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
    global udp_url, bboxes, auto_restart_timer, tak_host, ocr_seconds, tak_port, cot_port, location_ratio, plane_max_speed_mps, nmea_mode, nmea_port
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
            "plane_max_speed_mps": float(plane_max_speed_mps),
            "boxes": bboxes,
            "restart_timer": auto_restart_timer,
            "nmea_mode": nmea_mode,
            "nmea_port": int(nmea_port)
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
    global udp_url, auto_restart_timer, tak_host, ocr_seconds, tak_port, cot_port, location_ratio, bboxes, plane_max_speed_mps, nmea_mode, nmea_port
    try:
        with open(file_path, "r") as f:
            config = json.load(f)
        udp_url = config.get("udp_url", udp_url)
        ocr_seconds = float(config.get("ocr_seconds",ocr_seconds))
        tak_host = config.get("tak_host", tak_host)
        tak_port = config.get("tak_port", tak_port)
        cot_port = config.get("cot_port", cot_port)
        location_ratio = config.get("location_ratio", location_ratio)
        plane_max_speed_mps = float(config.get("plane_max_speed_mps", plane_max_speed_mps))
        bboxes = config.get("boxes", bboxes)
        auto_restart_timer = config.get("restart_timer", auto_restart_timer)
        nmea_mode = bool(config.get("nmea_mode", nmea_mode))
        nmea_port = int(config.get("nmea_port", nmea_port))
        print(f"Configuration loaded from {file_path}")
    except FileNotFoundError:
        print(f"No configuration file found. Using default settings.")
    except Exception as e:
        print(f"Error loading configuration: {e}")

def extract_number_from_res(texts, allow_negative=False):
    """Extract the first integer found in a list of OCR text strings."""
    if not texts:
        return None

    pattern = r'-?\d+' if allow_negative else r'\d+'

    for value_text in texts:
        try:
            value_text = str(value_text).replace("O", "0").replace("o", "0")
            match = re.search(pattern, value_text)
            if match:
                return int(match.group(0))
        except Exception:
            continue
    return None


def project_target(lat, lon, azimuth_deg, elevation_deg, slant_m):
    """
    Projects a target point from platform position using azimuth,
    elevation, and slant range.
    Standalone function so it can be called from anywhere without self.
    """
    R = 6378137.0  # Earth radius (WGS84)

    az = math.radians(azimuth_deg)
    el = math.radians(elevation_deg)

    ground_range = slant_m * math.cos(el)

    d_lat = (ground_range * math.cos(az)) / R
    d_lon = (ground_range * math.sin(az)) / (R * math.cos(math.radians(lat)))

    tgt_lat = lat + math.degrees(d_lat)
    tgt_lon = lon + math.degrees(d_lon)

    return tgt_lat, tgt_lon


class AppLogic:
    def __init__(self, plane_max_speed_mps=200.0):
        self.last_saved_time = None  # Track the last time data was saved
        
        # --- PLANE predictor ---
        # max_speed is set at runtime from the UI / config.
        # bootstrap_confirm_n=3: need 3 consistent reads before locking anchor.
        # max_interpolation_age_s=10: after 10 s of rejects, force-accept next read.
        self.plane_predictor = LocationPredictor(
            max_speed_mps=plane_max_speed_mps,
            history_len=6,
            base_tolerance_m=150.0,
            tolerance_scale_per_reject=1.8,
            max_tolerance_scale=8.0,
            bootstrap_confirm_n=3,
            max_interpolation_age_s=10.0,
            name="PLATFORM"
        )

        # --- TARGET (camera LOB) predictor ---
        # Target can move fast during gimbal slew; bootstrap faster (2 reads)
        # since target position is less critical for initial anchor.
        self.target_predictor = LocationPredictor(
            max_speed_mps=plane_max_speed_mps * 2,  # target can move faster than plane during slew
            history_len=5,
            base_tolerance_m=100.0,
            tolerance_scale_per_reject=2.0,
            max_tolerance_scale=6.0,
            bootstrap_confirm_n=2,
            max_interpolation_age_s=8.0,
            name="TARGET"
        )

        # --- Numeric field validators ---
        # Altitude: 0–100 000 ft, max change 500 ft/s (very generous)
        self.alt_validator = NumericValidator(
            "ALTITUDE", min_val=0, max_val=100_000, max_change_per_sec=500
        )
        # Heading: 0–359 — wraps at 360, so we do NOT rate-limit (handled below)
        self.heading_validator = NumericValidator(
            "HEADING", min_val=0, max_val=359
        )
        # Target altitude
        self.target_alt_validator = NumericValidator(
            "TARGET_ALT", min_val=-1000, max_val=100_000, max_change_per_sec=500
        )
        # Slant range: 0–999 999 m, max change 200 m/s
        self.slant_validator = NumericValidator(
            "SLANT", min_val=0, max_val=999_999, max_change_per_sec=200
        )
        # Elevation: -90 to +90 degrees, max 30°/s
        self.elevation_validator = NumericValidator(
            "ELEVATION", min_val=-90, max_val=90, max_change_per_sec=30
        )
        # Azimuth: 0–359 — same wrap issue as heading; bounds only
        self.azimuth_validator = NumericValidator(
            "AZIMUTH", min_val=0, max_val=359
        )

    # ------------------------------------------------------------------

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
    
    def is_camera_stable(self):
        # Camera movement indicators
        if azimuth is None or elevation is None:
            return True

        if abs(azimuth) > 5 or abs(elevation) > 5:
            return False  # camera slewing

        return True

    def text_to_coordinates(self, n_text, e_text):
        """
        Parse coordinate texts using improved 8-digit DDMMSS.ss format.
        Auto-corrects misread degree symbols (removes extra '0' at position 3).
        
        Returns: (n_decimal, e_decimal) in decimal degrees format
        """
        # Clean coordinates (removes misread degree symbol if present)
        n_clean, n_dir = clean_coordinate_text(n_text)
        e_clean, e_dir = clean_coordinate_text(e_text)
        
        # Parse to decimal degrees
        n_decimal = parse_dms_to_decimal(n_clean, n_dir)
        e_decimal = parse_dms_to_decimal(e_clean, e_dir)
        
        return n_decimal, e_decimal
    
    def ocr_worker(self, frame_queue):    # OCR Worker Thread Function
        while True:
            frame, bbox, area_type = frame_queue.get()
            if frame is None:
                break
            if frame.shape[0] > 0 and frame.shape[1] > 0:
                start_time = time.time()
                self.process_frame(frame, bbox, area_type)
                end_time = time.time()
                processing_time = end_time - start_time
            frame_queue.task_done()


    def is_target_physically_valid(self, ocr_lat, ocr_lon):
        """
        Cross-check the OCR target location against where the camera ray
        (azimuth + elevation + slant) actually points.  If the OCR read is
        too far from the projected point, it's almost certainly garbage.

        Only rejects when we have ALL the inputs needed for the projection.
        """
        global old_n, old_e, azimuth, elevation, slant

        if None in (old_n, old_e, azimuth, elevation, slant):
            return True  # Not enough data → don't reject

        expected_lat, expected_lon = project_target(
            old_n, old_e, azimuth, elevation, slant
        )

        dist = LocationPredictor.haversine_m(
            expected_lat, expected_lon, ocr_lat, ocr_lon
        )

        if dist > 300:  # metres tolerance
            print(
                f"[GEOMETRY] TARGET REJECTED | "
                f"Δ={dist:.1f} m from camera ray"
            )
            return False

        return True


    def _ocr_texts(self, crop):
        """
        Run PaddleOCR 3.x on a crop and return the recognized text lines as a
        plain list of strings (top-to-bottom / left-to-right as PaddleOCR
        orders them). Returns [] on failure or no detection.
        """
        try:
            result = ocr.predict(crop)
        except Exception as e:
            print(f"OCR predict error: {e}")
            return []
        texts = []
        for r in result:
            try:
                texts.extend(list(r.get('rec_texts', []) or []))
            except Exception:
                try:
                    texts.extend(list(r['rec_texts']))
                except Exception:
                    pass
        return texts

    def process_frame(self, frame, bbox, area_type):

        global ocr, old_n, old_e, old_c_e, old_c_n, last_known_time, location_ratio, angle, udp_url, tak_host, ocr_seconds, tak_port, cot_port, location_ratio
        global altitude, heading, target_alt, slant, elevation, azimuth, nmea_mode, nmea_port

        now = time.time()   # single timestamp for all validators this tick

        x, y, w, h = bbox
        selected_area = frame[y:y + h, x:x + w]
        try:
            # `res` is the list of recognized text lines for this crop.
            # Kept as a single-iteration loop to preserve the original control flow.
            texts = self._ocr_texts(selected_area)
            if not texts:
                return

            for res in [texts]:
                if not res:
                    continue
                try:
                    if area_type == 'time':
                        if len(res) > 0:
                            time_text = res[0]
                            try:
                                parsed_time = datetime.strptime(time_text.strip(), "%H:%M:%S")
                                today = datetime.utcnow().date()
                                last_known_time = datetime.combine(today, parsed_time.time())
                            except Exception:
                                if last_known_time:
                                    last_known_time += timedelta(seconds=1)

                    elif area_type == 'altitude':
                        num = extract_number_from_res(res)
                        altitude = self.alt_validator.update(num, now)

                    elif area_type == 'target_alt':
                        num = extract_number_from_res(res)
                        target_alt = self.target_alt_validator.update(num, now)

                    elif area_type == 'slant':
                        num = extract_number_from_res(res)
                        slant = self.slant_validator.update(num, now)

                    elif area_type == 'heading':
                        num = extract_number_from_res(res)
                        # Heading wraps 359→0.  Only reject if out of 0-359 bounds;
                        # the NumericValidator already does that.
                        heading = self.heading_validator.update(num, now)

                    elif area_type == 'elevation':
                        num = extract_number_from_res(res, allow_negative=True)
                        elevation = self.elevation_validator.update(num, now)

                    elif area_type == 'azimuth':
                        num = extract_number_from_res(res, allow_negative=True)
                        azimuth = self.azimuth_validator.update(num, now)

                    elif area_type == 'camera_location':
                        n = None
                        e = None
                        if res and len(res) >= 2:
                            n, e = self.text_to_coordinates(res[0], res[1])

                        elif len(res) == 1:
                            if 'N' in res[0] or 'S' in res[0]:
                                split_char = 'S' if 'S' in res[0] else 'N'
                            else:
                                continue

                            rr = res[0].split(split_char)
                            n_text = rr[0] + split_char
                            e_text = rr[1]

                            n, e = self.text_to_coordinates(n_text, e_text)
                        else:
                            continue

                        if n is not None and e is not None:
                            # Run through the TARGET predictor (prediction +
                            # interpolation on reject).  Skip predictor entirely
                            # while camera is actively slewing — during a slew
                            # the target legitimately jumps.
                            if self.is_camera_stable():
                                result = self.target_predictor.update(n, e, now)
                                if result is not None:
                                    n, e = result
                                else:
                                    n, e = None, None  # still in bootstrap confirmation
                            else:
                                # Camera slewing: accept but still store in
                                # predictor history so the trend resets cleanly
                                # once slewing stops.
                                self.target_predictor.history.append((n, e, now))
                                self.target_predictor.consecutive_rejects = 0

                            if n is not None and e is not None:
                                old_c_n = n
                                old_c_e = e

                    elif area_type == 'angle':
                        angle = float(res[0])

                    if area_type == 'location':
                        n = None
                        e = None
                        if res and len(res) >= 2:
                            n, e = self.text_to_coordinates(res[0], res[1])

                        elif len(res) == 1:
                            if 'N' in res[0] or 'S' in res[0]:
                                split_char = 'S' if 'S' in res[0] else 'N'
                            else:
                                continue
                            rr = res[0].split(split_char)
                            n_text = rr[0] + split_char
                            e_text = rr[1]

                            n, e = self.text_to_coordinates(n_text, e_text)

                        else:
                            continue

                        # --- PLANE coordinate validation & prediction ---
                        if n is not None and e is not None:
                            # 1) Run through the PLANE predictor.  This handles
                            #    hard/soft rejection and returns an interpolated
                            #    position on reject, or None during bootstrap.
                            result = self.plane_predictor.update(n, e, now)

                            if result is not None:
                                n, e = result
                                # 2) Store as the current plane position.
                                old_n = n
                                old_e = e
                            # else: still in bootstrap confirmation, don't update old_n/old_e

                        # --- Send (only from 'location' tick) ---
                        callsign = "EAGLE"
                        target_uid = "CAMERA"

                        try:
                            if nmea_mode:
                                # ── NMEA MODE: send plane position as GPS sentences ──
                                if None not in (old_n, old_e):
                                    loc_n_dms = format_dms(abs(old_n), 'N' if old_n >= 0 else 'S')
                                    loc_e_dms = format_dms(abs(old_e), 'E' if old_e >= 0 else 'W')
                                    print(f"[NMEA] plane : {loc_n_dms}  {loc_e_dms}")

                                    plane_alt_m = feet_to_meters(altitude) if altitude is not None else 10.0
                                    # Speed: convert heading to course; speed unknown from OCR → 0 knots
                                    course = float(heading) if heading is not None else 0.0

                                    rmc = build_nmea_rmc(old_n, old_e, speed_knots=0.0, course=course)
                                    gga = build_nmea_gga(old_n, old_e, alt_m=plane_alt_m)

                                    nmea_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                                    nmea_sock.sendto(rmc.encode(), (tak_host, nmea_port))
                                    nmea_sock.sendto(gga.encode(), (tak_host, nmea_port))
                                    nmea_sock.close()

                                    print(f"[NMEA] Sent RMC+GGA → {tak_host}:{nmea_port} ✓")
                                    print()
                                else:
                                    missing = []
                                    if old_n is None: missing.append("location_lat")
                                    if old_e is None: missing.append("location_lon")
                                    print(f"[NMEA] Waiting — Missing {', '.join(missing)}")
                            else:
                                # ── CoT XML MODE (normal) ──
                                if None not in (old_c_n, old_c_e, last_known_time, old_n, old_e):
                                    # Format coordinates for display
                                    loc_n_dms = format_dms(abs(old_n), 'N' if old_n >= 0 else 'S')
                                    loc_e_dms = format_dms(abs(old_e), 'E' if old_e >= 0 else 'W')
                                    tgt_n_dms = format_dms(abs(old_c_n), 'N' if old_c_n >= 0 else 'S')
                                    tgt_e_dms = format_dms(abs(old_c_e), 'E' if old_c_e >= 0 else 'W')

                                    print(f"location : {loc_n_dms}  {loc_e_dms}")
                                    print(f"target :   {tgt_n_dms}  {tgt_e_dms}")
                                    print(f"time : {last_known_time.strftime('%H:%M:%S')}")

                                    # Build and send CoT XML
                                    plane_alt_m = feet_to_meters(altitude)
                                    plane_cot_xml = build_plane_cot(old_n, old_e, plane_alt_m, callsign, last_known_time, target_uid)
                                    target_cot_xml = build_target_cot(old_c_n, old_c_e, target_uid, callsign, last_known_time)

                                    sock.sendto(plane_cot_xml.encode("utf-8"), (tak_host, cot_port))
                                    sock.sendto(target_cot_xml.encode("utf-8"), (tak_host, cot_port))

                                    print("CoT: Sent ✓")
                                    print()
                                else:
                                    missing = []
                                    if old_c_n is None: missing.append("camera_lat")
                                    if old_c_e is None: missing.append("camera_lon")
                                    if old_n is None: missing.append("location_lat")
                                    if old_e is None: missing.append("location_lon")
                                    if last_known_time is None: missing.append("time")
                                    print(f"CoT: Error - Missing {', '.join(missing)}")

                        except Exception as e:
                            print(f"Send Error - {str(e)}")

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
                    n_location_ratio, n_plane_max_speed_mps):
        global ocr, sock, selecting, bboxes, current_area_type, area_types, current_area_index, frame, \
            udp_url,ocr_seconds, tak_host, tak_port, cot_port, location_ratio, old_e, old_n, old_c_n, old_c_e, plane_max_speed_mps
        udp_url = n_udp_url
        tak_host = n_tak_host
        ocr_seconds = n_ocr_seconds
        tak_port = int(n_tak_port)
        cot_port = int(n_cot_port)
        plane_max_speed_mps = float(n_plane_max_speed_mps)
        old_n = None
        old_e = None
        old_c_n = None
        old_c_e = None
        # PaddleOCR 3.x: default PP-OCRv6 models auto-download on first run.
        # Doc-orientation / unwarping / textline-orientation are disabled — the
        # overlay text is small, upright and fixed-position, so they only add cost.
        # CPU only on this machine (no CUDA on Apple Silicon).
        ocr = PaddleOCR(
            lang='en',
            use_doc_orientation_classify=False,
            use_doc_unwarping=False,
            use_textline_orientation=False,
        )

        print("PaddleOCR 3.x initialized (CPU, PP-OCRv6 default models)")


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
    global restartFlag, app_logic, config_file, auto_restart_timer, nmea_mode, nmea_port
    max_spd = float(max_speed_entry.get())
    nmea_mode = nmea_mode_var.get()
    nmea_port = int(nmea_port_entry.get())
    app_logic = AppLogic(plane_max_speed_mps=max_spd)
    restartFlag = True
    auto_restart_timer = restartTimer_entry.get()
    thread = threading.Thread(
        target=app_logic.main_method,
        args=(
            udp_url_entry.get(), tak_host_entry.get(), tak_port_entry.get(), cot_port_entry.get(),
            ocr_seconds_entry.get(), location_ratio_entry.get(), max_speed_entry.get()),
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
root.geometry("400x600")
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

max_speed_label = tk.Label(root, text="Max Speed (m/s):", fg="white", bg="#2e2e2e", font=label_font)
max_speed_label.grid(row=4, column=0, sticky="w", padx=10, pady=5)
max_speed_entry = tk.Entry(root, font=font, bg="#3a3a3a", fg="white", insertbackground="white")
max_speed_entry.insert(0, plane_max_speed_mps)
max_speed_entry.grid(row=4, column=1, padx=15, pady=5)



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

# ── NMEA GPS mode toggle ──────────────────────────────────────────────────
nmea_mode_var = tk.BooleanVar(value=nmea_mode)

def on_nmea_toggle():
    global nmea_mode
    nmea_mode = nmea_mode_var.get()
    if nmea_mode:
        nmea_port_entry.config(state="normal")
        nmea_port_label.config(fg="white")
    else:
        nmea_port_entry.config(state="disabled")
        nmea_port_label.config(fg="#888888")

nmea_toggle = tk.Checkbutton(
    root,
    text="NMEA GPS Mode (plane position only)",
    variable=nmea_mode_var,
    command=on_nmea_toggle,
    fg="white", bg="#2e2e2e",
    selectcolor="#3a3a3a",
    activebackground="#2e2e2e",
    activeforeground="white",
    font=("Arial", 10, "bold")
)
nmea_toggle.grid(row=13, column=0, columnspan=2, padx=10, pady=(10, 2), sticky="w")

nmea_port_label = tk.Label(root, text="NMEA UDP Port:", fg="white", bg="#2e2e2e", font=label_font)
nmea_port_label.grid(row=14, column=0, sticky="w", padx=10, pady=5)
nmea_port_entry = tk.Entry(root, font=font, bg="#3a3a3a", fg="white", insertbackground="white")
nmea_port_entry.insert(0, nmea_port)
nmea_port_entry.grid(row=14, column=1, padx=15, pady=5)

# Apply initial state
on_nmea_toggle()
# ─────────────────────────────────────────────────────────────────────────

root.protocol("WM_DELETE_WINDOW", on_closing)

# Run the Tkinter event loop
root.mainloop()
