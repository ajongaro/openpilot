#!/usr/bin/env python3
"""Extract what openpilot and the car actually did on each drive (no replay), one row per modelV2 frame.

usage: PYTHONPATH=/data/openpilot python live_extract.py OUTDIR ROUTE [ROUTE ...]
Writes OUTDIR/<route>.live.npz. Cheap: reads logs only.
"""
import os, sys, glob, time
import numpy as np
import zstandard

try:
  from cereal import log
except ImportError:
  from openpilot.cereal import log

REALDATA = "/data/media/0/realdata"
EVENTS = ("fcw", "stockFcw", "stockAeb", "radarFault", "pedalPressed", "buttonCancel", "resumeRequired")
COLS = ["t", "vEgo", "aEgo", "standstill", "brake", "gas", "cruise_on", "enabled", "active", "longActive",
        "accel_cmd", "plan_aTarget", "plan_fcw", "plan_hasLead",
        "lead_present", "lead_d", "lead_vRel", "lead_radar", "lead_prob",
        "cs_stockAeb", "cs_stockFcw", "radar_pts"] + [f"ev_{e}" for e in EVENTS]


def events_until_truncation(raw):
  it = iter(log.Event.read_multiple_bytes(raw))
  while True:
    try:
      ev = next(it)
    except StopIteration:
      return
    except Exception as e:
      if "segmentSize" in str(e) or "Premature EOF" in str(e):
        return
      raise
    yield ev


def onroad():
  try:
    return open("/data/params/d/IsOnroad").read().strip() == "1"
  except FileNotFoundError:
    return False


def extract(route, outdir):
  segs = sorted(glob.glob(f"{REALDATA}/{route}--*"), key=lambda p: int(p.rsplit("--", 1)[1]))
  segs = [s for s in segs if os.path.exists(f"{s}/rlog.zst")]
  if not segs:
    return "no rlogs"
  latest, rows, op_long, fp, branch = {}, [], None, None, None
  ev_names = set()
  for s in segs:
    if onroad():
      raise RuntimeError("car went onroad, stopping")
    raw = zstandard.ZstdDecompressor().stream_reader(open(f"{s}/rlog.zst", "rb")).read()
    for ev in events_until_truncation(raw):
      w = ev.which()
      if w == "carParams" and op_long is None:
        op_long, fp = bool(ev.carParams.openpilotLongitudinalControl), ev.carParams.carFingerprint
      elif w == "initData" and branch is None:
        branch = ev.initData.gitBranch
      elif w == "onroadEvents":
        ev_names = {str(e.name) for e in ev.onroadEvents}
      elif w in ("carState", "selfdriveState", "carControl", "longitudinalPlan", "radarState", "radarTracks"):
        latest[w] = getattr(ev, w)
      elif w == "modelV2":
        if not all(k in latest for k in ("carState", "selfdriveState")):
          continue
        cs, ss = latest["carState"], latest["selfdriveState"]
        cc, lp, rs, rt = (latest.get(k) for k in ("carControl", "longitudinalPlan", "radarState", "radarTracks"))
        l = rs.leadOne if rs is not None else None
        rows.append([ev.logMonoTime / 1e9, cs.vEgo, cs.aEgo, float(cs.standstill), float(cs.brakePressed), float(cs.gasPressed),
                     float(cs.cruiseState.enabled), float(ss.enabled), float(ss.active),
                     float(cc.longActive) if cc is not None else np.nan, cc.actuators.accel if cc is not None else np.nan,
                     lp.aTarget if lp is not None else np.nan, float(lp.fcw) if lp is not None else np.nan,
                     float(lp.hasLead) if lp is not None else np.nan,
                     float(l.present) if l is not None else np.nan, l.dRel if l is not None and l.present else np.nan,
                     l.vRel if l is not None and l.present else np.nan, float(l.radar) if l is not None else np.nan,
                     l.modelProb if l is not None else np.nan,
                     float(cs.stockAeb), float(cs.stockFcw), float(len(rt.points)) if rt is not None else np.nan] +
                    [float(e in ev_names) for e in EVENTS])
  if not rows:
    return "no usable frames"
  np.savez_compressed(f"{outdir}/{route}.live.npz", data=np.array(rows), cols=np.array(COLS),
                      op_long=bool(op_long), fingerprint=str(fp), branch=str(branch))
  return f"{len(rows)} frames, opLong={op_long}, branch={branch}"


def main():
  outdir, routes = sys.argv[1], sys.argv[2:]
  os.makedirs(outdir, exist_ok=True)
  for r in routes:
    if os.path.exists(f"{outdir}/{r}.live.npz"):
      continue
    t0 = time.time()
    try:
      res = extract(r, outdir)
    except RuntimeError as e:
      print(f"STOP: {e}", flush=True); sys.exit(2)
    except Exception as e:
      res = f"ERROR {type(e).__name__}: {e}"
    print(f"{time.strftime('%H:%M:%S')} {r}: {res} [{time.time()-t0:.0f}s]", flush=True)


if __name__ == "__main__":
  main()
