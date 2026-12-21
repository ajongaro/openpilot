#!/usr/bin/env python3
"""Cut a scrubbed ARS510 radar fixture out of a recorded drive (runs on the comma).

usage: PYTHONPATH=/data/openpilot python make_fixture.py ROUTE START_SEG START_S DURATION_S OUTDIR

Keeps only the radar's ACC-target frames (0x235 / 0x237 / 0x239) and its event-state frame (0x196) on bus 1.
Scrubbing: each frame is re-encoded from its DBC signals only (undecoded bits become zero), CHECK_BYTE is zeroed,
the radar's cycle clock and all times are shifted to start at zero. Nothing else from the drive is kept
(no GPS, video, device id, VIN, wall-clock time, ego speed or car-bus traffic).

The decoder is run on the original and on the scrubbed frames; the fixture is written only if both
give identical output. That output is saved as the expected result.
"""
import sys, glob, json, gzip
import zstandard
try:
  from cereal import log
except ImportError:
  from openpilot.cereal import log
from opendbc.can.dbc import DBC
from opendbc.can.packer import set_value
from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR

ADDRS = (0x196, 0x235, 0x237, 0x239)
DBC_NAME = "toyota_tss2_ars510"


def events(path):
  raw = zstandard.ZstdDecompressor().stream_reader(open(path, "rb")).read()
  it = iter(log.Event.read_multiple_bytes(raw))
  while True:
    try:
      yield next(it)
    except StopIteration:
      return
    except Exception as e:
      if "segmentSize" in str(e) or "Premature EOF" in str(e):
        return  # segment cut short by a power loss
      raise


def run_decoder(groups):
  CP = CarInterface.get_params(CAR.TOYOTA_RAV4_TSS2_2023, gen_empty_fingerprint(), [], True, False, False)
  RI = CarInterface.RadarInterface(CP)
  out = []
  for gi, (t_ns, frames) in enumerate(groups):
    rd = RI.update([(t_ns + 10**9, [CanData(a, bytes(d), 1) for a, d in frames])])
    if rd is None:
      continue
    out.append(dict(g=gi, pts=[[int(p.trackId), round(float(p.dRel), 4), round(float(p.yRel), 4), round(float(p.vRel), 4)] for p in rd.points],
                    canError=bool(rd.errors.canError), fault=bool(rd.errors.radarUnavailableTemporary)))
  return out


def main():
  route, seg0, start_s, dur_s, outdir = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
  segs = sorted(glob.glob(f"/data/media/0/realdata/{route}--*"), key=lambda p: int(p.rsplit("--", 1)[1]))
  segs = [s for s in segs if int(s.rsplit("--", 1)[1]) >= seg0]
  base = None
  groups = []
  for s in segs:
    for ev in events(f"{s}/rlog.zst"):
      if ev.which() != "can":
        continue
      if base is None:  # initData carries the drive's start time, so start from the first CAN message
        base = ev.logMonoTime + int(start_s * 1e9)
      if ev.logMonoTime < base:
        continue
      rel = ev.logMonoTime - base
      if rel > dur_s * 1e9:
        break
      frames = [(m.address, bytes(m.dat)) for m in ev.can if m.src == 1 and m.address in ADDRS]
      if frames:
        groups.append((rel, frames))
    else:
      continue
    break

  dbc = DBC(DBC_NAME)
  ts0 = None
  scrubbed = []
  for rel, frames in groups:
    new_frames = []
    for addr, dat in frames:
      msg = dbc.addr_to_msg[addr]
      new = bytearray(len(dat))
      for name, sig in msg.sigs.items():
        raw = sig.get_raw_value(dat)
        if name == "CHECK_BYTE":
          raw = 0
        elif name == "TIMESTAMP":
          ts0 = raw if ts0 is None else ts0
          raw = (raw - ts0) % (1 << 32)
        set_value(new, sig, raw)
      new_frames.append((addr, bytes(new)))
    scrubbed.append((rel, new_frames))

  if not groups:
    sys.exit("no radar frames in the window")
  orig_out, scrub_out = run_decoder(groups), run_decoder(scrubbed)
  if orig_out != scrub_out:
    bad = next(i for i, (a, b) in enumerate(zip(orig_out, scrub_out)) if a != b)
    sys.exit(f"scrubbing changed the decoder output at report {bad}: {orig_out[bad]} vs {scrub_out[bad]}")
  n_pts = sum(1 for r in scrub_out if r["pts"])
  print(f"{len(groups)} CAN groups, {sum(len(f) for _, f in groups)} frames, {len(scrub_out)} radar reports, "
        f"{n_pts} with a target, faults {sum(r['fault'] for r in scrub_out)}; scrubbed output identical to original")

  fixture = dict(description="Continental ARS510 (RAV4 Hybrid 2023-25, fw 8821F0R03100) bus-1 ACC target and event-state "
                             "frames from a real drive, scrubbed: only DBC signals kept, CHECK_BYTE zeroed, times and the "
                             "radar cycle clock rebased to zero.",
                 addresses=[hex(a) for a in ADDRS],
                 groups=[[rel // 1000, [[a, d.hex()] for a, d in fr]] for rel, fr in scrubbed])  # microseconds
  with gzip.open(f"{outdir}/ars510_fixture.json.gz", "wt") as f:
    json.dump(fixture, f, separators=(",", ":"))
  with gzip.open(f"{outdir}/ars510_expected.json.gz", "wt") as f:
    json.dump(scrub_out, f, separators=(",", ":"))


if __name__ == "__main__":
  main()
