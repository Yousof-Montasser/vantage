Archived prototypes — kept for reference, NOT used by the app.
  OfflineVersion1.py   - early file-based Tkinter prototype
  StreamVersion1.py    - UDP-stream prototype (OBS)
  StrVr4_GPS_test.py   - most advanced prototype (CoT + NMEA + filters); source of the current design
  dict.txt             - PaddleOCR 2.x char dict (3.x uses bundled dicts)
The live app is ../app.py (GUI) / ../run_headless.py (CLI), built on ocr_engine.py,
coordinate_parser.py and tak_cot.py.
