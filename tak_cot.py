"""
tak_cot.py
==========

Single source of truth for building TAK messages (Cursor-on-Target XML).

These templates previously lived, duplicated, inside both run_headless.py and
StrVr4_GPS_test.py. Keeping one copy here means the message format can only ever
change in one place.

The XML matches the ground-truth CoT format used by the original app:
  * plane  -> a friendly air track (type "a-f-A-M-F-Q")
  * target -> a hostile/point-of-interest (type "b-m-p-s-p-i") linked to the plane
"""

from datetime import datetime, timedelta, timezone


def feet_to_meters(feet):
    """Feet -> metres (0.0 for None). Used for the plane's hae altitude."""
    return float(feet) * 0.3048 if feet is not None else 0.0


def _iso_now():
    """(time, stale) ISO strings — 'now' and 'now + 10s' in UTC, millis-Z form."""
    tdt = datetime.now(timezone.utc).replace(microsecond=0)
    return (tdt.strftime("%Y-%m-%dT%H:%M:%S.000Z"),
            (tdt + timedelta(seconds=10)).strftime("%Y-%m-%dT%H:%M:%S.000Z"))


def build_plane_cot(lat, lon, alt_m, callsign, target_uid=None):
    """CoT event for the aircraft. `target_uid` is unused (kept for signature
    compatibility with the original)."""
    time_iso, stale_iso = _iso_now()
    return (
        f'<event version="2.0"\n        uid="{callsign}"\n        type="a-f-A-M-F-Q"\n'
        f'        how="m-g"\n        time="{time_iso}"\n        start="{time_iso}"\n'
        f'        stale="{stale_iso}">\n'
        f'    <point lat="{lat:.7f}" lon="{lon:.7f}" hae="{alt_m:.1f}" ce="5.0" le="5.0"/>\n'
        f'    <detail>\n        <contact callsign="{callsign}"/>\n'
        f'        <takv device="OCR-FLIR" os="python" version="1.0"/>\n    </detail>\n    </event>'
    )


def build_target_cot(lat, lon, target_uid, plane_uid):
    """CoT event for the camera target, linked to the plane."""
    time_iso, stale_iso = _iso_now()
    return (
        f'<event version="2.0"\n        uid="{target_uid}"\n        type="b-m-p-s-p-i"\n'
        f'        how="m-g"\n        time="{time_iso}"\n        start="{time_iso}"\n'
        f'        stale="{stale_iso}">\n'
        f'    <point lat="{lat:.6f}" lon="{lon:.7f}" hae="0.0" ce="5.0" le="5.0"/>\n'
        f'    <detail>\n        <contact callsign="{target_uid}"/>\n'
        f'        <takv device="OCR-FLIR" os="python" version="1.0"/>\n'
        f'        <link uid="{plane_uid}" relation="p-s"/>\n    </detail>\n    </event>'
    )


def cot_for(parsed, callsign="EAGLE", target_uid="CAMERA"):
    """
    Build the CoT messages implied by a parsed OCR result dict.

    Expects parsed["location"] and parsed["camera_location"] to each be a
    (lat, lon) tuple or None, and parsed["altitude"] to be feet or None.

    Returns a list of (label, xml) pairs — only for the coordinates that are
    present — e.g. [("plane", "<event.../>"), ("target", "<event.../>")].
    """
    out = []
    plane = parsed.get("location")
    target = parsed.get("camera_location")
    if plane and None not in plane:
        out.append(("plane", build_plane_cot(
            plane[0], plane[1], feet_to_meters(parsed.get("altitude")), callsign, target_uid)))
    if target and None not in target:
        out.append(("target", build_target_cot(target[0], target[1], target_uid, callsign)))
    return out
