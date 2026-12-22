#!/usr/bin/env python3
"""Runs on the comma: which software build each drive was recorded on.

usage: PYTHONPATH=/data/openpilot python build_info.py     (prints one JSON object, route -> build)

Reads only the first message of each drive's first small log (qlog), so it takes a moment for every drive.
"""
import os, json, glob
import zstandard
try:
  from cereal import log
except ImportError:
  from openpilot.cereal import log

ROOT = "/data/media/0/realdata"
first = {}
for d in glob.glob(f"{ROOT}/*--*--*"):
  route, seg = os.path.basename(d).rsplit("--", 1)
  if seg.isdigit() and (route not in first or int(seg) < first[route][0]) and os.path.exists(f"{d}/qlog.zst"):
    first[route] = (int(seg), d)
out = {}
for route, (_, d) in sorted(first.items()):
  try:
    raw = zstandard.ZstdDecompressor().stream_reader(open(f"{d}/qlog.zst", "rb")).read(1 << 20)
    for ev in log.Event.read_multiple_bytes(raw):
      if ev.which() == "initData":
        i = ev.initData
        out[route] = dict(commit=i.gitCommit, branch=i.gitBranch, version=i.version, src=i.gitSrcCommit,
                          src_date=(i.gitSrcCommitDate.split() + ["", ""])[1])
        break
  except Exception:
    pass  # a log cut short: the drive just has no build recorded
print(json.dumps(out))
