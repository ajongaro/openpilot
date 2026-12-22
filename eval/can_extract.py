#!/usr/bin/env python3
"""Runs on the comma: copy the radar's raw CAN frames out of a drive's logs, for decoding elsewhere.

usage: can_extract.py OUTDIR ROUTE [ROUTE ...]

Keeps the radar bus (bus 1) object list and target frames, and the car's speed and yaw rate from bus 0. Reads only;
changes nothing on the device but OUTDIR.
"""
import os, sys, glob
import numpy as np
import zstandard

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_extract import events_until_truncation, onroad, REALDATA   # same log reading as the nightly job

KEEP = {1: {0x80, 0x235, 0x237, 0x192, 0x194, 0x196, 0x100}, 0: {0xB4, 0x24}}


def extract(route, outdir):
  segs = sorted(glob.glob(f"{REALDATA}/{route}--*"), key=lambda p: int(p.rsplit("--", 1)[1]))
  segs = [s for s in segs if os.path.exists(f"{s}/rlog.zst")]
  t, bus, addr, data = [], [], [], []
  for s in segs:
    if onroad():
      raise RuntimeError("car went onroad, stopping")
    raw = zstandard.ZstdDecompressor().stream_reader(open(f"{s}/rlog.zst", "rb")).read()
    for ev in events_until_truncation(raw):
      if ev.which() != "can":
        continue
      ts = ev.logMonoTime * 1e-9
      for m in ev.can:
        if m.src in KEEP and m.address in KEEP[m.src] and len(m.dat) == 8:
          t.append(ts); bus.append(m.src); addr.append(m.address); data.append(bytes(m.dat))
  # write under another name first, so a run that is stopped never leaves a short file behind
  tmp = f"{outdir}/.{route}.tmp.npz"
  np.savez_compressed(tmp, t=np.array(t), bus=np.array(bus, np.uint8), addr=np.array(addr, np.uint16),
                      data=np.frombuffer(b"".join(data), np.uint8).reshape(-1, 8))
  os.replace(tmp, f"{outdir}/{route}.can.npz")
  return f"{len(segs)} segments, {len(t)} frames"


if __name__ == "__main__":
  os.makedirs(sys.argv[1], exist_ok=True)
  for r in sys.argv[2:]:
    print(r, extract(r, sys.argv[1]), flush=True)
