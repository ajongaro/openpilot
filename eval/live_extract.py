#!/usr/bin/env python3
"""Extract what openpilot and the car actually did on each drive (no replay), one row per modelV2 frame.

usage: PYTHONPATH=/data/openpilot python live_extract.py OUTDIR ROUTE [ROUTE ...]
Writes OUTDIR/<route>.live.npz. Cheap: reads logs only. Besides the per-frame table it saves the drive's
wall-clock offset, every disengagement with the events that caused it, and every alert shown.
FORMAT changes when the output does; eval/run.sh re-extracts every drive when it differs from the comma's copy.
"""
import os, sys, glob, time, json
import numpy as np
import zstandard

try:
  from cereal import log
except ImportError:
  from openpilot.cereal import log

FORMAT = 3
REALDATA = "/data/media/0/realdata"
EVENTS = ("fcw", "stockFcw", "stockAeb", "radarFault", "pedalPressed", "buttonCancel", "resumeRequired",
          "preLaneChangeLeft", "preLaneChangeRight", "laneChange", "laneChangeBlocked")
COLS = ["t", "vEgo", "aEgo", "standstill", "brake", "gas", "cruise_on", "enabled", "active", "longActive",
        "accel_cmd", "plan_aTarget", "plan_fcw", "plan_hasLead",
        "lead_present", "lead_d", "lead_vRel", "lead_radar", "lead_prob",
        "cs_stockAeb", "cs_stockFcw", "radar_pts"] + [f"ev_{e}" for e in EVENTS] + ["latActive", "plan_source", "steer_pressed", "set_speed",
        "bs_left", "bs_right", "blinker_left", "blinker_right", "steer_angle", "steer_torque", "curv_desired", "curv_actual", "steer_saturated"]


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
  wall_off = float("nan")            # wall-clock seconds minus log seconds (last value: the clock may sync mid-drive)
  disengagements, alerts = [], []    # [t, "event+event", kind] and [t, text1, text2, status, type]
  recent_disable, was_enabled, last_alert = [], False, ""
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
      elif w == "clocks":
        wall_off = (ev.clocks.wallTimeNanos - ev.logMonoTime) / 1e9
      elif w == "onroadEvents":
        ev_names = {str(e.name) for e in ev.onroadEvents}
        t = ev.logMonoTime / 1e9
        dis = [(str(e.name), "immediate" if e.immediateDisable else "soft" if e.softDisable else "user")
               for e in ev.onroadEvents if e.userDisable or e.softDisable or e.immediateDisable]
        if dis:
          recent_disable = [(t, dis)] + [x for x in recent_disable if t - x[0] < 1.0]
          # the events for a disengagement can be logged just after the state change
          if disengagements and t - disengagements[-1][0] < 0.3:
            names = set(filter(None, disengagements[-1][1].split("+"))) | {n for n, _ in dis}
            disengagements[-1][1] = "+".join(sorted(names))
            if not disengagements[-1][2]:
              disengagements[-1][2] = dis[0][1]
      elif w == "selfdriveState":
        ss_, t = ev.selfdriveState, ev.logMonoTime / 1e9
        latest[w] = ss_
        if was_enabled and not ss_.enabled:
          dis = [d for tt, ds in recent_disable if t - tt < 0.6 for d in ds]
          disengagements.append([t, "+".join(sorted({n for n, _ in dis})), dis[0][1] if dis else ""])
        was_enabled = bool(ss_.enabled)
        if ss_.alertText1 != last_alert:
          last_alert = ss_.alertText1
          if last_alert:
            alerts.append([t, ss_.alertText1, ss_.alertText2, str(ss_.alertStatus), ss_.alertType])
      elif w == "controlsState":
        ct = ev.controlsState
        lat = getattr(ct.lateralControlState, ct.lateralControlState.which(), None)
        latest[w] = (float(ct.curvature), float(getattr(lat, "saturated", False)))
      elif w in ("carState", "carControl", "longitudinalPlan", "radarState", "radarTracks"):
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
                    [float(e in ev_names) for e in EVENTS] +
                    [float(cc.latActive) if cc is not None else np.nan,
                     float(lp.longitudinalPlanSource.raw) if lp is not None else np.nan,
                     float(cs.steeringPressed), cs.cruiseState.speed,
                     float(cs.leftBlindspot), float(cs.rightBlindspot), float(cs.leftBlinker), float(cs.rightBlinker),
                     cs.steeringAngleDeg, cs.steeringTorque, cc.actuators.curvature if cc is not None else np.nan,
                     latest["controlsState"][0] if "controlsState" in latest else np.nan,
                     latest["controlsState"][1] if "controlsState" in latest else np.nan])
  if not rows:
    return "no usable frames"
  np.savez_compressed(f"{outdir}/{route}.live.npz", data=np.array(rows), cols=np.array(COLS),
                      op_long=bool(op_long), fingerprint=str(fp), branch=str(branch), format=FORMAT, wall_off=wall_off,
                      disengagements=json.dumps(disengagements), alerts=json.dumps(alerts),
                      source_names=np.array(list(log.LongitudinalPlan.LongitudinalPlanSource.schema.enumerants)))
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
