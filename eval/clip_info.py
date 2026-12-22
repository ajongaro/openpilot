#!/usr/bin/env python3
"""Runs on the comma: where each segment's low-res video (qcamera.ts) sits in log time, and the camera calibration.

usage: PYTHONPATH=/data/openpilot python clip_info.py ROUTE...   (prints one JSON object)

Reads only the small qlogs. For each route: per segment the capture time of its first video frame and the frame
count, plus the last calibrated camera angles (roll, pitch, yaw) and camera height.
"""
import sys, glob, json
import zstandard
try:
  from cereal import log
except ImportError:
  from openpilot.cereal import log

ROOT = "/data/media/0/realdata"
out = {}
for route in sys.argv[1:]:
  segs, rpy, height = {}, None, None
  for d in glob.glob(f"{ROOT}/{route}--*"):
    seg = int(d.rsplit("--", 1)[1])
    try:
      raw = zstandard.ZstdDecompressor().stream_reader(open(f"{d}/qlog.zst", "rb")).read()
    except Exception:
      continue
    first, n = None, 0
    try:
      for ev in log.Event.read_multiple_bytes(raw):
        w = ev.which()
        if w in ("qNarrowRoadEncodeIdx", "qRoadEncodeIdx"):
          n += 1
          if first is None:
            first = getattr(ev, w).timestampEof
        elif w in ("extrinsicsCalibration", "liveCalibration"):
          cal = getattr(ev, w)
          if str(cal.calStatus) == "calibrated" and len(cal.rpyCalib) == 3:
            rpy, height = list(cal.rpyCalib), (cal.height[0] if len(cal.height) else height)
    except Exception:
      pass  # log cut short by a power loss: keep what was read
    if first is not None:
      segs[seg] = [first / 1e9, n]
  out[route] = dict(segs=segs, rpy=rpy, height=height)
print(json.dumps(out))
