"""
coordinate_parser.py
====================

Intelligent parser that turns RAW OCR coordinate text into usable decimal
degrees by imposing what we *already know* about the input format, and by
REPAIRING the predictable ways OCR damages that format instead of throwing
the read away.

What we know about the burned-in overlay coordinates (DMS, no spaces in GT):

    Latitude   :  DD ° MM ' SS.ss " (N|S)     -> 2 degree digits
    Longitude  :  DDD ° MM ' SS.ss " (E|W)     -> up to 3 degree digits

So the numeric core is, in fixed order:
    degrees (2 or 3)  |  minutes (2)  |  seconds (2)  |  fractional seconds (2)

Known OCR failure modes this parser repairs (not discards):
  1. The degree symbol  '°'  is frequently misread as a digit (usually '0',
     sometimes '8'/'9') and inserted right after the degree digits. That makes
     the digit string one character too long. We detect the over-length and
     drop the spurious degree-position digit.
  2. The minute tick  "'"  and second tick  '"'  are read as stray characters
     (1, ", :, etc.) or dropped entirely. We ignore all non-digits and rebuild
     the structure positionally, so these never matter.
  3. Spaces are sometimes inserted between groups. Stripped before parsing.

This is a FIRST-CUT reconstruction. The repair heuristics (esp. #1) are meant
to be tuned against a corpus of real raw-OCR-vs-truth strings — that data-driven
tuning is the next step once we have a live feed running.

Public contract (used by StrVr4_GPS_test.py):
    clean_coordinate_text(text) -> (clean_digit_string, hemisphere)
    parse_dms_to_decimal(clean_digit_string, hemisphere) -> float | None
    format_dms(decimal_value, hemisphere) -> "DD°MM'SS.ss\"H"
"""

import re


_HEMI_LAT = ("N", "S")
_HEMI_LON = ("E", "W")


def _detect_hemisphere(text):
    """Return the first N/S/E/W found (uppercased), or None."""
    for ch in text.upper():
        if ch in ("N", "S", "E", "W"):
            return ch
    return None


def clean_coordinate_text(text, default_hemi=None):
    """
    Reduce a raw OCR coordinate token to (clean_digit_string, hemisphere).

    clean_digit_string keeps only digits and a single decimal point, with the
    spurious degree-position digit removed when we can prove the string is one
    digit too long for its hemisphere.

    Repairs two common OCR failure modes (both gated on conditions a correct
    read never has, so good reads are untouched):
      * Fix A — a decimal point appearing BEFORE any digit is dropped. A DMS
        token always starts with a degree digit, so a leading '.' is always OCR
        garbage (e.g. "N. 122..." bleeding a stray dot into the longitude).
      * Fix B — if OCR dropped the hemisphere letter entirely, fall back to
        `default_hemi` (the caller's last-known hemisphere for this axis).
        Hemisphere is effectively constant during a flight, so this only ever
        supplies a letter OCR lost — it never overrides one that is present.

    Returns (digits, hemisphere). Either element may be falsy if undetectable;
    callers should guard for None downstream.
    """
    if text is None:
        return "", default_hemi

    text = str(text).strip()
    # Fix B: use the detected hemisphere, else the caller's carried-forward one.
    hemi = _detect_hemisphere(text) or default_hemi

    # Keep digits and the first decimal point that FOLLOWS a digit.
    kept = []
    seen_dot = False
    seen_digit = False
    for ch in text:
        if ch.isdigit():
            kept.append(ch)
            seen_digit = True
        elif ch == "." and seen_digit and not seen_dot:   # Fix A: no leading dot
            kept.append(ch)
            seen_dot = True
    digits = "".join(kept)

    digits = _repair_degree_symbol(digits, hemi)
    return digits, hemi


def _expected_int_len(hemi):
    """
    Expected count of INTEGER digits (degrees+minutes+seconds, excluding the
    fractional part) for a hemisphere:
        lat -> 2 deg + 2 min + 2 sec = 6
        lon -> 3 deg + 2 min + 2 sec = 7  (degrees may legitimately be 2 if <100,
                                           handled by the parser, not here)
    """
    if hemi in _HEMI_LON:
        return 7
    return 6


def _repair_degree_symbol(digits, hemi):
    """
    Repair failure mode #1: a misread degree symbol inserted as an extra digit
    right after the degree digits.

    Strategy: split into integer part and fractional part. The integer part
    should hold deg+min+sec digits. If it is exactly ONE longer than expected,
    the extra digit sits at the degree boundary (index 2 for lat, index 3 for
    lon) — drop that one character. We deliberately do not "correct" when the
    length is short or more than one long, to avoid inventing data.
    """
    if not digits:
        return digits

    if "." in digits:
        int_part, frac_part = digits.split(".", 1)
    else:
        int_part, frac_part = digits, ""

    expected = _expected_int_len(hemi)
    deg_digits = 3 if hemi in _HEMI_LON else 2

    if len(int_part) == expected + 1:
        # Drop the spurious degree-position digit (the misread '°').
        int_part = int_part[:deg_digits] + int_part[deg_digits + 1:]

    return int_part + ("." + frac_part if frac_part else "")


def parse_dms_to_decimal(clean_digits, hemisphere):
    """
    Convert a cleaned digit string + hemisphere into decimal degrees.

    Positional layout (after cleaning/repair):
        lat: D D M M S S . s s
        lon: D D D M M S S . s s   (or D D M M S S . s s when degrees < 100)

    Returns a float, or None if the string is too short / unparseable.
    """
    if not clean_digits or hemisphere is None:
        return None

    if "." in clean_digits:
        int_part, frac_part = clean_digits.split(".", 1)
    else:
        int_part, frac_part = clean_digits, ""

    # Decide degree-digit count.
    if hemisphere in _HEMI_LON:
        # 7 integer digits -> 3 deg; 6 -> 2 deg (longitude < 100°).
        deg_len = 3 if len(int_part) >= 7 else 2
    else:
        deg_len = 2

    # Need at least degrees + minutes + seconds integer digits.
    if len(int_part) < deg_len + 4:
        return None

    try:
        deg = int(int_part[:deg_len])
        minutes = int(int_part[deg_len:deg_len + 2])
        sec_int = int_part[deg_len + 2:deg_len + 4]
        seconds = float(sec_int + ("." + frac_part if frac_part else ""))
    except ValueError:
        return None

    if not (0 <= minutes < 60) or not (0 <= seconds < 60):
        # Structure didn't hold — refuse rather than emit a wrong coordinate.
        return None

    decimal = deg + minutes / 60.0 + seconds / 3600.0
    if hemisphere in ("S", "W"):
        decimal = -decimal
    return decimal


def format_dms(decimal_value, hemisphere):
    """
    Format a decimal-degree value back into a DMS display string:
        "DD°MM'SS.ss\"H"  (lat)   /   "DDD°MM'SS.ss\"H"  (lon)
    Used only for human-readable console output.
    """
    if decimal_value is None:
        return ""
    value = abs(float(decimal_value))
    deg = int(value)
    minutes_full = (value - deg) * 60.0
    minutes = int(minutes_full)
    seconds = (minutes_full - minutes) * 60.0

    deg_width = 3 if hemisphere in _HEMI_LON else 2
    return f"{deg:0{deg_width}d}°{minutes:02d}'{seconds:05.2f}\"{hemisphere}"
