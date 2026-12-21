#!/usr/bin/env python3
"""Replay recorded drives through openpilot's real radard + longitudinal planner, twice:
  vision: no radar points (what the car ran before the patch)
  radar:  the patched Toyota RadarInterface decoding the ARS510 from the logged CAN
Runs on the comma against the installed tree. Open loop: the car's motion is what was logged.

usage: PYTHONPATH=/data/openpilot python replay_drive.py OUTDIR ROUTE [ROUTE ...]
Writes OUTDIR/<route>.npz with one row per modelV2 frame (20 Hz).
"""
import os, sys, glob, time
from collections import defaultdict
import numpy as np
import zstandard

try:
  from cereal import log
except ImportError:
  from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR
from openpilot.selfdrive.controls.radard import RadarD
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

REALDATA = "/data/media/0/realdata"
NEEDED = ("carState", "controlsState", "selfdriveState", "modelV2")


class SM:
  """Just enough of SubMaster for RadarD and LongitudinalPlanner, fed from a log."""
  def __init__(self, shared=None):
    self.shared = shared
    self.data, self.recv_frame, self.seen, self.logMonoTime = {}, defaultdict(int), defaultdict(bool), defaultdict(int)
    self.frame = 0

  def put(self, key, msg, mono):
    self.data[key] = msg
    self.frame += 1
    self.recv_frame[key] = self.frame
    self.seen[key] = True
    self.logMonoTime[key] = mono

  def __getitem__(self, key):
    if key in self.data:
      return self.data[key]
    return self.shared[key]

  def all_checks(self, *args):
    return True


class VehicleParams:
  roll = 0.0


def onroad():
  try:
    return open("/data/params/d/IsOnroad").read().strip() == "1"
  except FileNotFoundError:
    return False


def to_capnp_tracks(rd):
  msg = messaging.new_message("radarTracks")
  rt = msg.radarTracks
  pts = rt.init("points", len(rd.points))
  for i, p in enumerate(rd.points):
    pts[i].trackId, pts[i].dRel, pts[i].yRel, pts[i].vRel = int(p.trackId), float(p.dRel), float(p.yRel), float(p.vRel)
  for f in ("canError", "radarUnavailableTemporary"):
    setattr(rt.errors, f, bool(getattr(rd.errors, f)))
  return msg.radarTracks


def events_until_truncation(raw):
  """A segment cut short by a power loss ends mid-message: keep everything before the cut."""
  it = iter(log.Event.read_multiple_bytes(raw))
  while True:
    try:
      ev = next(it)
    except StopIteration:
      return
    except Exception as e:
      if "segmentSize" in str(e) or "Premature EOF" in str(e):
        print(f"  truncated log, keeping events before the cut ({str(e)[:60]})", flush=True)
        return
      raise
    yield ev


def lead_fields(l):
  if not l.present:
    return [0.0, np.nan, np.nan, np.nan, np.nan, 0.0, l.modelProb]
  return [1.0, l.dRel, l.vRel, l.vLead, l.aLeadK, float(l.radar), l.modelProb]


LEAD_COLS = ["present", "dRel", "vRel", "vLead", "aLeadK", "radar", "modelProb"]
COLS = (["t", "vEgo", "aEgo", "standstill", "enabled", "longActive", "vCruise", "gas", "brake",
         "model_prob", "model_x", "model_v", "model_y",
         "rad_has", "rad_d", "rad_v", "rad_y", "rad_canErr", "rad_fault",
         "log_lead_present", "log_lead_d", "log_aTarget"] +
        [f"{v}_{c}" for v in ("vis", "rad") for c in LEAD_COLS] +
        [f"{v}_{c}" for v in ("vis", "rad") for c in ("aTarget", "source", "fcw", "crash")])


def replay_route(route, outdir):
  segs = sorted(glob.glob(f"{REALDATA}/{route}--*"), key=lambda p: int(p.rsplit("--", 1)[1]))
  segs = [s for s in segs if os.path.exists(f"{s}/rlog.zst")]
  if not segs:
    return "no rlogs"

  first_cp = None
  shared = SM()
  shared.data["vehicleParameters"] = VehicleParams()
  variants = {}
  rows = []
  last_rr = None
  empty_rr = messaging.new_message("radarTracks").radarTracks
  RI = None
  cur_rad = [0.0, np.nan, np.nan, np.nan, 0.0, 0.0]

  for s in segs:
    if onroad():
      raise RuntimeError("car went onroad, stopping")
    raw = zstandard.ZstdDecompressor().stream_reader(open(f"{s}/rlog.zst", "rb")).read()
    for ev in events_until_truncation(raw):
      w = ev.which()
      mono = ev.logMonoTime
      if w == "carParams" and first_cp is None:
        first_cp = ev.carParams
        if first_cp.carFingerprint != "TOYOTA_RAV4_TSS2_2023":
          return f"not a RAV4 2023 drive ({first_cp.carFingerprint})"
        op_long = bool(first_cp.openpilotLongitudinalControl)
        CP = CarInterface.get_params(CAR.TOYOTA_RAV4_TSS2_2023, gen_empty_fingerprint(), [], op_long, False, False)
        RI = CarInterface.RadarInterface(CP)
        for v in ("vis", "rad"):
          variants[v] = dict(sm=SM(shared), rd=RadarD(first_cp.radarDelay), lp=LongitudinalPlanner(first_cp))
      elif w == "can" and RI is not None:
        rd = RI.update([(mono, [CanData(m.address, bytes(m.dat), m.src) for m in ev.can])])
        if rd is not None:
          last_rr = to_capnp_tracks(rd)
          p = rd.points[0] if rd.points else None
          cur_rad = [1.0 if p else 0.0, p.dRel if p else np.nan, p.vRel if p else np.nan, p.yRel if p else np.nan,
                     float(rd.errors.canError), float(rd.errors.radarUnavailableTemporary)]
      elif w in ("carState", "controlsState", "selfdriveState", "carControl", "radarState", "longitudinalPlan"):
        shared.put(w, getattr(ev, w), mono)
      elif w == "modelV2":
        shared.put(w, ev.modelV2, mono)
        if not variants or not all(shared.seen[k] for k in NEEDED):
          continue
        out = {}
        for v, st in variants.items():
          sm = st["sm"]
          sm.frame, sm.seen, sm.recv_frame, sm.logMonoTime = shared.frame, shared.seen, shared.recv_frame, shared.logMonoTime
          rr = (last_rr if last_rr is not None else empty_rr) if v == "rad" else empty_rr
          st["rd"].update(sm, rr)
          sm.data["radarState"] = st["rd"].radar_state
          st["lp"].update(sm)
          lp = st["lp"]
          out[v] = lead_fields(st["rd"].radar_state.leadOne) + [float(lp.output_a_target), float(lp.mpc.source.raw if hasattr(lp.mpc.source, "raw") else int(lp.mpc.source)),
                                                               float(lp.fcw), float(lp.mpc.crash_cnt)]
        cs, ss, md = shared["carState"], shared["selfdriveState"], shared["modelV2"]
        cc = shared.data.get("carControl")
        ml = md.leadsV3[0] if len(md.leadsV3) else None
        lrs = shared.data.get("radarState")
        llp = shared.data.get("longitudinalPlan")
        row = [mono / 1e9, cs.vEgo, cs.aEgo, float(cs.standstill), float(ss.enabled), float(cc.longActive) if cc is not None else np.nan,
               cs.vCruise, float(cs.gasPressed), float(cs.brakePressed),
               ml.prob if ml else np.nan, ml.x[0] if ml else np.nan, ml.v[0] if ml else np.nan, ml.y[0] if ml else np.nan,
               *cur_rad,
               float(lrs.leadOne.present) if lrs is not None else np.nan, lrs.leadOne.dRel if lrs is not None else np.nan,
               llp.aTarget if llp is not None else np.nan]
        vis, rad = out["vis"], out["rad"]
        rows.append(row + vis[:7] + rad[:7] + vis[7:] + rad[7:])

  if not rows:
    return "no usable frames"
  arr = np.array(rows, dtype=np.float64)
  np.savez_compressed(f"{outdir}/{route}.npz", data=arr, cols=np.array(COLS),
                      op_long=bool(first_cp.openpilotLongitudinalControl), segments=len(segs))
  return f"{len(rows)} frames ({len(rows)/20/60:.1f} min), opLong={bool(first_cp.openpilotLongitudinalControl)}"


def main():
  outdir, routes = sys.argv[1], sys.argv[2:]
  os.makedirs(outdir, exist_ok=True)
  for r in routes:
    if os.path.exists(f"{outdir}/{r}.npz"):
      print(f"{r}: done already", flush=True)
      continue
    t0 = time.time()
    try:
      res = replay_route(r, outdir)
    except RuntimeError as e:
      print(f"STOP: {e}", flush=True)
      sys.exit(2)
    except Exception as e:
      import traceback; traceback.print_exc()
      res = f"ERROR {type(e).__name__}: {e}"
    print(f"{time.strftime('%H:%M:%S')} {r}: {res} [{time.time()-t0:.0f}s]", flush=True)


if __name__ == "__main__":
  main()
