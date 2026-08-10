"""
ocr_engine.py
=============

The reusable OCR core, independent of any UI or transport. Both the CLI
(run_headless.py) and the GUI app build on this so there's one engine.

Responsibilities:
  * hold the recognition-only PaddleOCR model,
  * crop the configured ROIs from a frame,
  * recognize + parse each field (coordinates via the hemisphere-carry-forward
    CoordinateChannel; scalars via simple extractors),
  * return a plain `parsed` dict — it does NOT build or send TAK messages
    (that's tak_cot.py's job) and knows nothing about sockets or windows.

`parsed` shape:
    {
      "location":        (lat, lon) | None,   # plane
      "camera_location": (lat, lon) | None,   # target
      "time":            "HH:MM:SS" | None,
      "altitude"/"heading"/... : int | None,
      <other ROI names>: [raw text, ...],
    }
"""

import re

from coordinate_parser import clean_coordinate_text, parse_dms_to_decimal


# ROIs measured from PaddleOCR's full-frame detection on the FLIR test video
# (1920x1080). (x, y, w, h). These are the DEFAULT layout; the GUI will let the
# user draw/save their own per camera sensor.
DEFAULT_ROIS = {
    "location":        (22,   54, 495, 38),   # plane lat/lon  (top-left)
    "camera_location": (1400, 54, 495, 38),   # target lat/lon (top-right)
    "heading":         (405,  84, 115, 34),   # plane HDG  e.g. 345°T
    "altitude":        (118, 112, 115, 37),   # ALT 515 FT
    "time":            (20,  227, 165, 35),   # 20:46:07 Z
    "target_alt":      (1510,112, 100, 37),   # ELV 26 FT
    "slant":           (1774,112, 130, 38),   # SLT 219 M
    "elevation":       (760, 994,  80, 40),   # -37°
    "azimuth":         (1077,996,  85, 38),   # 283°
}

# Field roles
COORD_FIELDS = ("location", "camera_location")
NUMERIC_FIELDS = ("heading", "altitude", "target_alt", "slant", "elevation", "azimuth")
SIGNED_FIELDS = ("elevation", "azimuth")  # may be negative


# ---------------------------------------------------------------------------
# Field extractors
# ---------------------------------------------------------------------------
def recognize(rec, crop):
    """Recognition-only on one crop -> list of text line(s) (usually one)."""
    try:
        r = rec.predict(crop)
    except Exception as e:
        print(f"  OCR error: {e}")
        return []
    return [d.get("rec_text", "") for d in r] if r else []


def extract_int(texts, allow_negative=False):
    pattern = r"-?\d+" if allow_negative else r"\d+"
    for t in texts:
        t = str(t).replace("O", "0").replace("o", "0")
        m = re.search(pattern, t)
        if m:
            return int(m.group(0))
    return None


def extract_time(texts):
    for t in texts:
        m = re.search(r"(\d{1,2}):(\d{2}):(\d{2})", str(t))
        if m:
            return m.group(0)
    return None


def split_coord(texts):
    """Split rec-only coordinate text into (n_text, e_text). Returns (None, None)
    if a latitude hemisphere (N/S) can't be located."""
    if len(texts) >= 2:
        return texts[0], texts[1]
    if len(texts) == 1:
        s = texts[0]
        split_char = "S" if "S" in s else ("N" if "N" in s else None)
        if split_char is None:
            return None, None
        parts = s.split(split_char)
        if len(parts) < 2:
            return None, None
        return parts[0] + split_char, parts[1]
    return None, None


def texts_to_latlon(texts, lat_hemi=None, lon_hemi=None):
    """Stateless parse of coordinate text -> (lat, lon). Optional carried-forward
    hemispheres feed Fix B. The live pipeline uses CoordinateChannel instead."""
    n_text, e_text = split_coord(texts)
    if n_text is None:
        return None, None
    nc, nd = clean_coordinate_text(n_text, default_hemi=lat_hemi)
    ec, ed = clean_coordinate_text(e_text, default_hemi=lon_hemi)
    return parse_dms_to_decimal(nc, nd), parse_dms_to_decimal(ec, ed)


class CoordinateChannel:
    """Stateful per-field coordinate extractor with hemisphere carry-forward
    (Fix B): remembers the last good N/S and E/W so that when OCR drops the
    hemisphere letter, we can still resolve the read. Returns (lat, lon), or
    None when the read can't be parsed. It never alters a parsed value."""

    def __init__(self, name):
        self.name = name
        self.last_lat_hemi = None
        self.last_lon_hemi = None

    def update(self, texts):
        n_text, e_text = split_coord(texts)
        if n_text is None:
            return None
        nc, nd = clean_coordinate_text(n_text, default_hemi=self.last_lat_hemi)
        ec, ed = clean_coordinate_text(e_text, default_hemi=self.last_lon_hemi)
        lat = parse_dms_to_decimal(nc, nd)
        lon = parse_dms_to_decimal(ec, ed)
        if lat is None or lon is None:
            return None
        if nd in ("N", "S"):
            self.last_lat_hemi = nd
        if ed in ("E", "W"):
            self.last_lon_hemi = ed
        return (lat, lon)


def crop_rois(frame, rois):
    """Crop each ROI (x, y, w, h) from a frame -> {name: crop}. Copies so the
    crops are independent of the source frame (safe to pass across processes)."""
    return {k: frame[y:y + h, x:x + w].copy() for k, (x, y, w, h) in rois.items()}


class OCRPipeline:
    """Owns the recognizer + per-field coordinate channels for one run.
    Give it a frame or pre-cropped ROIs; get back a `parsed` dict."""

    def __init__(self, rois=None, lang="en"):
        # Imported here so simply importing this module (e.g. in the GUI main
        # process, which only needs crop_rois/DEFAULT_ROIS) does not load Paddle.
        from paddleocr import TextRecognition
        self.rois = dict(rois) if rois else dict(DEFAULT_ROIS)
        self.rec = TextRecognition()
        self.plane = CoordinateChannel("plane")
        self.target = CoordinateChannel("target")

    def process_crops(self, crops):
        parsed = {}
        for field, crop in crops.items():
            txts = recognize(self.rec, crop)
            if field == "location":
                parsed[field] = self.plane.update(txts)
            elif field == "camera_location":
                parsed[field] = self.target.update(txts)
            elif field == "time":
                parsed[field] = extract_time(txts)
            elif field in NUMERIC_FIELDS:
                parsed[field] = extract_int(txts, allow_negative=field in SIGNED_FIELDS)
            else:
                parsed[field] = txts
        return parsed

    def process_frame(self, frame):
        return self.process_crops(crop_rois(frame, self.rois))
