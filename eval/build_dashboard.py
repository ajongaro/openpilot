#!/usr/bin/env python3
"""Build a single-file interactive dashboard from the evaluation results.

usage: build_dashboard.py RESULTS_DIR   (reads npz/, live/ and events.csv; writes RESULTS_DIR/dashboard.html)

Run analyze.py first: the flagged replay episodes come from its events.csv. The page embeds every drive at the
full 20 Hz (gzip, decompressed in the browser when a drive is opened) and needs no network.
"""
import sys, glob, os, csv, json, gzip, base64
import numpy as np

DT = 0.05
HERE = os.path.dirname(os.path.abspath(__file__))

# (name, scale) of the int16 channels stored per drive; NaN is stored as -32768
CHANNELS = [("v", 100), ("aEgo", 100), ("vis_d", 50), ("rad_d", 50), ("raw_d", 50), ("vis_vrel", 100),
            ("rad_vrel", 100), ("vis_a", 100), ("rad_a", 100), ("cmd", 100), ("vis_y", 100), ("raw_y", 100), ("src", 1), ("lat_des", 100), ("lat_act", 100), ("sat", 1), ("flags", 1)]
FLAGS = ["engaged", "brake", "gas", "vis_present", "rad_present", "rad_backed", "cruise_on", "rad_has", "standstill",
         "lat", "steer", "enabled", "bs_left", "bs_right", "lane_change"]
SOURCES = ["cruise setting", "lead car", "driving model"]   # what set openpilot's speed plan (src channel 0, 1, 2)
NO_CLIP = {"disengage", "alert", "lane_change", "op_stop", "new_lead"}    # too frequent to cut a dashcam clip for each

# openpilot event names behind a disengagement, in plain words
REASONS = {"pedalPressed": "pedal pressed", "pcmDisable": "car's cruise switched off", "buttonCancel": "cancel button",
           "brakeHold": "brake hold", "parkBrake": "parking brake", "wrongGear": "gear not in drive", "doorOpen": "door open",
           "seatbeltNotLatched": "seatbelt unlatched", "speedTooLow": "speed too low", "steerUnavailable": "steering unavailable",
           "steerTempUnavailable": "steering temporarily unavailable", "espDisabled": "stability control off",
           "wrongCarMode": "main cruise switch off", "wrongCruiseMode": "wrong cruise mode", "reverseGear": "reverse gear",
           "accFaulted": "cruise fault", "radarFault": "radar fault", "calibrationInvalid": "calibration invalid",
           "posenetInvalid": "model unsure of road", "commIssue": "process communication issue", "overheat": "device overheated",
           "lowSpeedLockout": "low-speed lockout", "manualRestart": "manual restart needed", "resumeRequired": "resume required"}


def reason_text(names):
  names = [n for n in names.split("+") if n]
  # the car's cruise dropping out is a consequence when the driver did something
  if len(names) > 1 and "pcmDisable" in names:
    names.remove("pcmDisable")
  return " + ".join(REASONS.get(n, n) for n in names) or "not recorded"

CAM_W, CAM_H, CAM_F = 1344, 760, 1141.5   # comma four road camera (openpilot common/transformations/camera.py)

DIFF_BINS = np.round(np.arange(-3.0, 3.0001, 0.1), 2)    # radar plan - camera plan, m/s^2
DIST_BINS = np.round(np.arange(-5.0, 5.0001, 0.25), 2)   # radar lead distance - camera lead distance, m
TRACK_BINS = np.round(np.arange(0, 1.0001, 0.02), 2)     # |aEgo(t+0.3) - command(t)|, m/s^2
STEER_BINS = np.round(np.arange(-1.5, 1.5001, 0.1), 2)   # sideways acceleration delivered minus asked, m/s^2

GAP_BINS = np.round(np.arange(0, 4.0001, 0.2), 2)        # seconds behind the lead while following
STOPGAP_BINS = np.round(np.arange(0, 12.0001, 1.0), 2)   # metres behind the lead once stopped
DECEL_BINS = np.round(np.arange(0, 4.0001, 0.25), 2)     # hardest braking on the way to a stop, m/s^2
GO_BINS = np.round(np.arange(0, 5.0001, 0.25), 2)        # seconds from the lead moving off to this car moving
ACC_BINS = np.round(np.arange(-4.0, 3.0001, 0.25), 2)    # acceleration, m/s^2
JERK_BINS = np.round(np.arange(0, 4.0001, 0.2), 2)       # how fast acceleration changes, m/s^3
NEWLEAD_BINS = np.round(np.arange(-3.0, 3.0001, 0.25), 2)  # camera's first sighting minus radar's, s (+ = radar first)
BANDS = [0, 40, 70, 100, 1e9]                            # km/h
MODES = ["op", "toyota", "you"]                          # who controlled speed


def hist(x, bins):
  x = np.asarray(x, float)
  x = x[np.isfinite(x)]
  return np.histogram(np.clip(x, bins[0], bins[-1] - 1e-6), bins)[0].tolist()


def lead_onsets(present, d, v):
  """Frames where a new lead shows up (none for the second before, or one 8 m closer) and then stays for 2 s."""
  out, last = [], -999
  for i in np.flatnonzero(present & (v >= 8)):
    if i < 20 or i >= len(d) - 40 or i - last < 60:
      continue
    prev = present[i - 20:i]
    if prev.any() and not (prev.sum() >= 10 and present[i - 1] and d[i - 1] - d[i] >= 5 and np.nanmedian(d[i - 20:i][prev]) - d[i] >= 8):
      continue
    nxt = present[i:i + 40]
    if nxt.mean() < 0.8 or np.nanmax(np.abs(d[i:i + 40][nxt] - d[i])) > 10:
      continue
    out.append(int(i)); last = i
  return out


# Episodes looked at by hand, keyed by (first hex digits of the route, kind, "seg:sec")
NOTES = {
  ("0000002c", "less_braking", "5:56"): "Camera glitch: its distance jumped from 11.7 to 8.2 m. Radar was right.",
  ("0000003f", "less_braking", "10:19"): "Camera glitch. Radar was right.",
  ("00000050", "less_braking", "7:16"): "Radar was about 0.3 s late to see the lead braking.",
  ("00000033", "less_braking", "4:05"): "Not reviewed in detail.",
  ("0000000d", "more_braking", "3:30"): "Real emergency (driver braked to -5.6). Radar plan reached -3.5 before the camera plan.",
  ("00000026", "more_braking", "21:10"): "Real emergency (driver braked to -7.5). Radar plan reached -3.5 before the camera plan.",
  ("00000013", "more_braking", "4:54"): "Camera lost the lead. Radar was right.",
  ("00000023", "more_braking", "11:02"): "Camera lost the lead. Radar was right.",
  ("00000024", "more_braking", "38:10"): "Lead lost by both sensors.",
  ("0000002b", "more_braking", "11:52"): "Lead lost by both sensors.",
  ("00000024", "more_braking", "40:09"): "Lead lost by both sensors.",
  ("00000016", "more_braking", "14:08"): "Lead lost by both sensors.",
}


def load(f):
  z = np.load(f)
  d, cols = z["data"], list(z["cols"])
  return z, (lambda n: d[:, cols.index(n)])


def rising(x):
  x = np.nan_to_num(x) > 0.5
  return np.where(x & ~np.r_[False, x[:-1]])[0]


def num(x, n=2):
  x = float(x)
  return None if np.isnan(x) else round(x, n)


def main():
  root = sys.argv[1]
  files = sorted(glob.glob(f"{root}/npz/*.npz"))
  replay_events = {}
  if os.path.exists(f"{root}/events.csv"):
    for e in csv.DictReader(open(f"{root}/events.csv")):
      replay_events.setdefault(e["route"], []).append(e)

  drives, events, blobs = [], [], []
  for di, f in enumerate(files):
    route = os.path.basename(f)[:-4]
    z, c = load(f)
    n = len(c("t"))
    t = c("t") - c("t")[0]
    op_long = bool(z["op_long"])
    v = c("vEgo")
    moving = v > 1.0
    engaged = (c("longActive") == 1) & op_long
    vp, rp = c("vis_present") == 1, c("rad_present") == 1
    backed = rp & (c("rad_radar") == 1)
    vis_a, rad_a = c("vis_aTarget"), c("rad_aTarget")
    diff = rad_a - vis_a
    vis_d = np.where(vp, c("vis_dRel"), np.nan)
    rad_d = np.where(rp, c("rad_dRel"), np.nan)

    # the live log of the same drive, mapped onto the replay's frames
    cmd, src = np.full(n, np.nan), np.full(n, np.nan)
    cruise_on, lat, steer, en, bs_l, bs_r, lane_chg = (np.zeros(n, bool) for _ in range(7))
    wall, dis_reasons, n_lc, n_lc_blocked, dis_events, dis_turn = None, [], 0, 0, [], 0
    lat_des, lat_act, sat = np.full(n, np.nan), np.full(n, np.nan), np.full(n, np.nan)
    group, branch = "stock", ""
    live = dict(brake_over=0, brake_over_ttc6=0, brake_turn=0, brake_parked=0, brake_holding=0, brake_braking=0, gas_over=0, fcw=0, fault=0, eng=0, follow=0, follow_radar=0,
                hard_cmd=0, track=[0] * (len(TRACK_BINS) - 1))
    acc = dict(n=0, sv=0.0, sv2=0.0, sr=0.0, sr2=0.0, onsets=0, on_vis=0, on_rad=0)
    nb = len(BANDS) - 1
    x = dict(stop_op=0, stop_drv=0, stop_gap=hist([], STOPGAP_BINS), stop_peak=hist([], DECEL_BINS), go=hist([], GO_BINS), go_gas=0,
             gap=hist([], GAP_BINS), band_dis=[0] * nb, band_dis_turn=[0] * nb)
    lf = f"{root}/live/{route}.live.npz"
    if os.path.exists(lf):
      lz, lc = load(lf)
      branch = str(lz["branch"])
      lt = lc("t") - c("t")[0]
      idx = np.clip(np.searchsorted(t, lt), 0, n - 1)   # replay frame for each live frame
      ok = np.abs(t[idx] - lt) < 0.03
      la = lc("longActive") == 1
      cmd[idx[ok & la]] = lc("accel_cmd")[ok & la]
      cruise_on[idx[ok]] = lc("cruise_on")[ok] == 1
      lcols = list(lz["cols"])
      opt = lambda name: lc(name) if name in lcols else np.full(len(lt), np.nan)   # columns newer than the file
      lat[idx[ok]], steer[idx[ok]], en[idx[ok]] = opt("latActive")[ok] == 1, opt("steer_pressed")[ok] == 1, lc("enabled")[ok] == 1
      bs_l[idx[ok]], bs_r[idx[ok]] = opt("bs_left")[ok] == 1, opt("bs_right")[ok] == 1
      changing = np.nan_to_num(opt("ev_laneChange")) == 1
      lane_chg[idx[ok]] = changing[ok]
      side = lambda i: "left" if np.nan_to_num(opt("blinker_left"))[i] == 1 else "right" if np.nan_to_num(opt("blinker_right"))[i] == 1 else ""
      for i in rising(changing):
        n_lc += 1
        events.append(dict(k="lane_change", d=di, i=int(idx[i]), dur=0, kph=round(lc("vEgo")[i] * 3.6), eng=True, src="live",
                           why=f"Lane change {side(i)}".strip()))
      for i in rising(opt("ev_laneChangeBlocked")):
        n_lc_blocked += 1
        events.append(dict(k="lane_change_blocked", d=di, i=int(idx[i]), dur=0, kph=round(lc("vEgo")[i] * 3.6), eng=True, src="live",
                           why=f"Lane change {side(i)} blocked: car in blind spot".replace("  ", " ")))
      # steering: sideways acceleration openpilot asked for and what the car delivered (path curvature x speed^2)
      lat_des[idx[ok]], lat_act[idx[ok]] = (opt("curv_desired") * lc("vEgo") ** 2)[ok], (opt("curv_actual") * lc("vEgo") ** 2)[ok]
      sat[idx[ok]] = opt("steer_saturated")[ok]
      raw_src = opt("plan_source")
      src[idx[ok]] = np.select([raw_src == 0, (raw_src >= 1) & (raw_src <= 3), raw_src == 4], [0, 1, 2], np.nan)[ok]
      if "wall_off" in lz.files and np.isfinite(float(lz["wall_off"])):
        wall = round(float(c("t")[0]) + float(lz["wall_off"]))
      at = lambda ta: int(np.clip(np.searchsorted(t, ta - c("t")[0]), 0, n - 1))
      for ta, names, kind in (json.loads(str(lz["disengagements"])) if "disengagements" in lz.files else []):
        why = reason_text(names)
        dis_reasons.append(why)
        dis_events.append((ta, dict(k="disengage", d=di, i=at(ta), dur=0, kph=round(v[at(ta)] * 3.6), eng=True, src="live", why=why)))
      for a in (json.loads(str(lz["alerts"])) if "alerts" in lz.files else []):
        if a[3] != "normal":
          events.append(dict(k="alert", d=di, i=at(a[0]), dur=0, kph=round(v[at(a[0])] * 3.6), eng=bool(en[at(a[0])]), src="live",
                             why=" ".join(x for x in (a[1], a[2]) if x)))
      lv, lead = lc("vEgo"), lc("lead_present") == 1
      lmov = lv > 1
      # what the driver did next, measured over road covered (so waiting at a light does not matter):
      # heading swings 45 degrees within 150 m, or within 250 m with a blinker on -> a turn
      ldt = np.diff(lt, prepend=lt[0])
      odo = np.cumsum(np.nan_to_num(lv) * ldt)
      hdg = np.degrees(np.cumsum(np.nan_to_num(opt("curv_actual")) * np.nan_to_num(lv) * ldt))
      blink = (np.nan_to_num(opt("blinker_left")) == 1) | (np.nan_to_num(opt("blinker_right")) == 1)
      has_path = "curv_actual" in lcols

      def after(i):
        if not has_path:
          return None
        j1, j2 = (int(min(len(lt) - 1, np.searchsorted(odo, odo[i] + dist))) for dist in (150, 250))
        swing = lambda j: float(np.abs(hdg[i:j + 1] - hdg[i]).max())
        if swing(j1) >= 45 or (swing(j2) >= 45 and blink[i:j2 + 1].any()):
          return "turn"
        return "parked" if odo[-1] - odo[i] < 150 else "straight"

      def takeover(i):
        """turn / parked / straight while openpilot held speed / straight while it was already braking"""
        a = after(i)
        if a != "straight":
          return a
        return "braking" if lc("accel_cmd")[max(0, i - 2)] <= -0.3 else "holding"

      for ta, e in dis_events:
        e["after"] = after(int(np.clip(np.searchsorted(lc("t"), ta), 0, len(lt) - 1)))
        dis_turn += int(e["after"] in ("turn", "parked"))
        band = int(np.digitize(v[max(0, e["i"] - 20)] * 3.6, BANDS[1:-1]))
        x["band_dis_turn" if e["after"] in ("turn", "parked") else "band_dis"][band] += 1
        events.append(e)

      def live_event(kind, i):
        ttc = lc("lead_d")[i] / -lc("lead_vRel")[i] if lead[i] and lc("lead_vRel")[i] < -0.1 else np.nan
        events.append(dict(k=kind, d=di, i=int(idx[i]), dur=0, kph=round(lv[i] * 3.6), eng=bool(la[max(0, i - 1)]),
                           vd=num(lc("lead_d")[i], 1) if lead[i] else None, vv=num(lc("lead_vRel")[i], 1) if lead[i] else None,
                           ttc=num(ttc, 1), cmd=num(lc("accel_cmd")[max(0, i - 2)]), src="live"))
        return ttc

      if op_long:
        group = "alpha_radar" if branch.endswith("radar") or np.nansum(lc("lead_radar")) > 0 else "alpha_cam"
        live["eng"] = int((la & lmov).sum()); live["follow"] = int((la & lmov & lead).sum())
        live["follow_radar"] = int((la & lmov & lead & (lc("lead_radar") == 1)).sum())
        live["hard_cmd"] = int((la & lmov & (lc("accel_cmd") < -2)).sum())
        k = 6
        m = (la & lmov)[:-k]
        live["track"] = np.histogram(np.clip(np.abs(lc("aEgo")[k:][m] - lc("accel_cmd")[:-k][m]), 0, 0.999), TRACK_BINS)[0].tolist()
        for i in rising(lc("brake")):
          if i > 0 and la[i - 1]:
            live["brake_over"] += 1
            live["brake_over_ttc6"] += int(live_event("brake_override", i) < 6)
            events[-1]["take"] = takeover(i)
            if events[-1]["take"]:
              live["brake_" + events[-1]["take"]] += 1
        for i in rising(lc("gas")):
          if i > 0 and la[i - 1] and lmov[i]:
            live["gas_over"] += 1
            live_event("gas_override", i)
        for i in rising(np.maximum(np.nan_to_num(lc("plan_fcw")), lc("ev_fcw"))):
          live["fcw"] += 1
          live_event("op_fcw", i)
        for i in rising(lc("ev_radarFault")):
          live["fault"] += 1
          live_event("radar_fault_alert", i)
        # following gap, in seconds behind the lead
        fm = la & lead & (lv > 5) & (lc("brake") == 0)
        x["gap"] = hist((lc("lead_d") / np.where(lv > 0, lv, np.nan))[fm], GAP_BINS)
        # stops from speed while openpilot had speed control in the 15 s before
        gaps, peaks, gos = [], [], []
        for i in rising(lv < 0.3):
          w0 = max(0, i - 300)
          if i < 40 or np.nanmax(lv[w0:i]) < 3 or not la[w0:i].any():
            continue
          if not la[i - 1] or (lc("brake")[max(0, i - 100):i] > 0).any():
            x["stop_drv"] += 1
            continue
          x["stop_op"] += 1
          gap = float(lc("lead_d")[i]) if lead[i] and lc("lead_d")[i] <= 15 else np.nan
          peak = -float(np.nanmin(lc("aEgo")[w0:i]))
          gaps.append(gap); peaks.append(peak)
          moved = np.flatnonzero(lv[i:] > 0.5)
          why = f"{gap:.1f} m behind the car ahead" if np.isfinite(gap) else "no car ahead"
          if len(moved) and np.isfinite(gap):
            j = i + int(moved[0])
            went = np.flatnonzero(lead[i:j] & ((lv + np.nan_to_num(lc("lead_vRel")))[i:j] > 0.5))
            if len(went) and la[j]:
              k = i + int(went[0])
              gos.append((j - k) * DT)
              x["go_gas"] += int((lc("gas")[k:j + 1] > 0).any())
              why += f", moved off {(j - k) * DT:.1f} s after it did"
          events.append(dict(k="op_stop", d=di, i=int(idx[i]), dur=0, kph=round(float(np.nanmax(lv[w0:i])) * 3.6), eng=True, src="live",
                             why=why + f", hardest braking {peak:.1f} m/s²"))
        x.update(stop_gap=hist(gaps, STOPGAP_BINS), stop_peak=hist(peaks, DECEL_BINS), go=hist(gos, GO_BINS))
      else:
        # Toyota's own ACC against the two replayed plans (same rules as analyze_live.py)
        m = ok & (lc("cruise_on") == 1) & (lc("brake") == 0) & (lc("gas") == 0) & (lv > 1) & vp[idx]
        k = 6
        m2 = m[:-k]
        a_car = lc("aEgo")[k:][m2]
        ev_, er_ = vis_a[idx][:-k][m2] - a_car, rad_a[idx][:-k][m2] - a_car
        fm = m & (lv > 5)
        x["gap"] = hist((vis_d[idx] / np.where(lv > 0, lv, np.nan))[fm], GAP_BINS)
        acc.update(n=int(m2.sum()), sv=float(ev_.sum()), sv2=float((ev_ ** 2).sum()), sr=float(er_.sum()), sr2=float((er_ ** 2).sum()))
        for i in rising(m.astype(float) * (lc("aEgo") < -1.0)):
          j0 = max(0, i - 60)
          acc["onsets"] += 1
          acc["on_vis"] += int((vis_a[idx][j0:i + 20] < -1.0).any())
          acc["on_rad"] += int((rad_a[idx][j0:i + 20] < -1.0).any())
      for name, kind in (("cs_stockFcw", "toyota_fcw"), ("cs_stockAeb", "toyota_aeb")):
        for i in rising(lc(name)):
          live_event(kind, i)

    # flagged replay episodes (analyze.py), plus forward collision warnings only the radar replay raised
    for e in replay_events.get(route, []):
      i = int(np.clip(np.searchsorted(t, float(e["t"])), 0, n - 1))
      note = NOTES.get((route[:8], e["kind"], f"{e['seg']}:{int(e['sec']):02d}"))
      events.append(dict(k=e["kind"], d=di, i=i, dur=float(e["dur"]), kph=int(e["v_kph"]), eng=e["engaged"] == "True",
                         vd=num(e["vis_d"], 1), vv=num(e["vis_vrel"], 1), rd=num(e["rad_d"], 1), va=num(e["vis_a"]),
                         ra=num(e["rad_a"]), src="replay", note=note))
    for i in rising(c("rad_fcw")):
      if not (c("vis_fcw")[max(0, i - 20):i + 20] == 1).any():
        events.append(dict(k="radar_only_fcw", d=di, i=int(i), dur=0, kph=round(v[i] * 3.6), eng=bool(engaged[i]),
                           vd=num(vis_d[i], 1), rd=num(rad_d[i], 1), va=num(vis_a[i]), ra=num(rad_a[i]), src="replay",
                           note="Genuine: one of the two real emergencies."))

    # comfort: acceleration and how fast it changes, by who controlled speed
    a_s = np.convolve(np.nan_to_num(c("aEgo")), np.ones(10) / 10, "same")
    jerk = np.abs(np.r_[np.zeros(5), (a_s[10:] - a_s[:-10]) / (10 * DT), np.zeros(5)])
    toyota = cruise_on & (not op_long)
    who = dict(op=moving & engaged, toyota=moving & toyota, you=moving & ~engaged & ~toyota)
    x["comfort"] = {k: dict(n=int(m.sum()), a=hist(c("aEgo")[m], ACC_BINS), j=hist(jerk[m], JERK_BINS)) for k, m in who.items()}
    # where it is used: time by speed band
    band = np.digitize(v * 3.6, BANDS[1:-1])
    x["band_mov"] = [int((moving & (band == b)).sum()) for b in range(nb)]
    x["band_en"] = [int((moving & en & (band == b)).sum()) for b in range(nb)]
    x["band_lon"] = [int((moving & engaged & (band == b)).sum()) for b in range(nb)]
    # a new car ahead: which saw it first, the camera or the radar's own target?
    rh = c("rad_has") == 1
    raw = np.where(rh, c("rad_d"), np.nan)
    o_cam, o_rad, taken, leads_s, close_s = lead_onsets(vp, vis_d, v), lead_onsets(rh, raw, v), set(), [], []
    for i in o_cam:
      best = None
      for j in o_rad:
        k = max(i, j) + 10
        if j in taken or abs(i - j) > 60 or k >= n or not (vp[k] and rh[k]) or abs(vis_d[k] - raw[k]) > max(4, 0.15 * vis_d[k]):
          continue
        if best is None or abs(i - j) < abs(i - best):
          best = j
      if best is None:
        continue
      taken.add(best)
      lead_s, dist = (i - best) * DT, float(min(vis_d[i], raw[best]))
      leads_s.append(lead_s)
      if dist < 40:
        close_s.append(lead_s)
      first = "camera and radar together" if abs(lead_s) <= 0.1 else f"{'radar' if lead_s > 0 else 'camera'} first by {abs(lead_s):.1f} s"
      events.append(dict(k="new_lead", d=di, i=min(i, best), dur=0, kph=round(v[i] * 3.6), eng=bool(engaged[i]), src="replay",
                         vd=num(vis_d[i], 1), rd=num(raw[best], 1), why=first))
    x["new_lead"], x["new_lead_close"] = hist(leads_s, NEWLEAD_BINS), hist(close_s, NEWLEAD_BINS)
    order = lambda a: [sum(1 for q in a if q < -0.1), sum(1 for q in a if q > 0.1), sum(1 for q in a if abs(q) <= 0.1)]   # camera first, radar first, together
    x["nl"], x["nl_close"] = order(leads_s), order(close_s)

    # the radar's full object list, where the drive's raw radar frames were copied out (radar_objects.py)
    obj = None
    if os.path.exists(f"{root}/objects/{route}.json") and os.path.exists(f"{root}/objects/{route}.bin"):
      obj = json.load(open(f"{root}/objects/{route}.json"))
      for e in obj.pop("events"):
        events.append(dict(k="still_object", d=di, i=int(np.clip(np.searchsorted(t, e["t"] - c("t")[0]), 0, n - 1)), dur=0, kph=e["kph"],
                           eng=False, src="replay", why=e["why"]))

    # steering quality while openpilot steers above walking pace with hands off the wheel
    st = lat & ~steer & (v > 3) & np.isfinite(lat_des) & np.isfinite(lat_act)
    err = (lat_act - lat_des)[st]
    limit = lat & (np.nan_to_num(sat) == 1)
    steer_stats = dict(st_n=int(st.sum()), st_hist=np.histogram(np.clip(err, -1.499, 1.499), STEER_BINS)[0].tolist(),
                       st_abs=np.histogram(np.clip(np.abs(err), 0, 0.999), TRACK_BINS)[0].tolist(), st_limit=int((moving & limit).sum()))
    run = None
    for i, on in enumerate(np.append(limit, False)):
      if on and run is None:
        run = i
      elif not on and run is not None:
        if i - run >= 10:   # at the limit for half a second or more
          k = run + int(np.nanargmax(np.abs(lat_des[run:i]))) if np.isfinite(lat_des[run:i]).any() else run
          events.append(dict(k="steer_limit", d=di, i=run, dur=round((i - run) * DT, 2), kph=round(v[k] * 3.6), eng=True, src="live",
                             why=f"asked {lat_des[k]:+.1f} m/s², got {lat_act[k]:+.1f}" if np.isfinite(lat_des[k]) else ""))
        run = None

    # frame-to-frame lead distance jumps over 1 m, a measure of how steady each source is
    def jumps(d, valid):
      both = valid[1:] & valid[:-1] & moving[1:]
      return int((np.abs(np.diff(d))[both] > 1.0).sum()), int(both.sum())
    cam_j, cam_n = jumps(c("vis_dRel"), vp)
    rad_j, rad_n = jumps(c("rad_dRel"), backed)

    both = moving & vp & backed
    drives.append(dict(
      route=route, t0=float(c("t")[0]), wall=wall, en=int((moving & en).sum()), lat=int((moving & lat).sum()),
      steer_over=len(rising((lat & steer).astype(float))), dis=dis_reasons, dis_turn=dis_turn, **steer_stats, lane_changes=n_lc, lc_blocked=n_lc_blocked,
      bs=int((moving & (bs_l | bs_r)).sum()),
      src_all=[int((moving & (src == k)).sum()) for k in range(3)], src_eng=[int((moving & engaged & (src == k)).sum()) for k in range(3)],
      group=group, branch=branch, n=n, moving=int(moving.sum()), eng=int((moving & engaged).sum()),
      vis_lead=int((moving & vp).sum()), backed=int((moving & backed & vp).sum()), rad_has=int((moving & (c("rad_has") == 1)).sum()),
      fault=int((c("rad_fault") == 1).sum()), canerr=int((c("rad_canErr") == 1).sum()),
      hard_vis=int((moving & (vis_a < -2)).sum()), hard_rad=int((moving & (rad_a < -2)).sum()),
      differ=int((moving & (np.abs(diff) > 0.3)).sum()), cam_j=cam_j, cam_n=cam_n, rad_j=rad_j, rad_n=rad_n,
      vmax=round(float(v.max()) * 3.6), km=round(float(np.nansum(v)) * DT / 1000, 2),
      h_diff=np.histogram(np.clip(diff[moving & (np.abs(diff) > 0.05)], -2.999, 2.999), DIFF_BINS)[0].tolist(),
      h_dist=np.histogram(np.clip((c("rad_dRel") - c("vis_dRel"))[both], -4.999, 4.999), DIST_BINS)[0].tolist(),
      live=live, acc=acc, x=x, obj=obj))

    flags = np.zeros(n, np.int64)
    for b, m in enumerate([engaged, c("brake") > 0, c("gas") > 0, vp, rp, backed, cruise_on, c("rad_has") == 1, c("standstill") == 1,
                           lat, steer, en, bs_l, bs_r, lane_chg]):
      flags |= m.astype(np.int64) << b
    raw_d = np.where(c("rad_has") == 1, c("rad_d"), np.nan)
    chans = [v, c("aEgo"), vis_d, rad_d, raw_d, np.where(vp, c("vis_vRel"), np.nan), np.where(rp, c("rad_vRel"), np.nan),
             vis_a, rad_a, cmd, np.where(vp, -c("model_y"), np.nan), np.where(c("rad_has") == 1, c("rad_y"), np.nan), src, np.where(lat, lat_des, np.nan), lat_act, sat, flags]
    out = np.empty((len(chans), n), np.int16)
    for j, (x, (_, scale)) in enumerate(zip(chans, CHANNELS)):
      q = np.clip(np.round(np.nan_to_num(np.asarray(x, float), nan=0) * scale), -32767, 32767)
      out[j] = np.where(np.isnan(np.asarray(x, float)), -32768, q)
    blobs.append(base64.b64encode(gzip.compress(out.astype("<i2").tobytes(), 9, mtime=0)).decode())

  # dashcam clips cut by make_clips.py, and the camera geometry needed to draw on them
  json.dump([dict(route=drives[e["d"]]["route"], t=drives[e["d"]]["t0"] + e["i"] * DT, dur=e["dur"]) for e in events if e["k"] not in NO_CLIP],
            open(f"{root}/clip_plan.json", "w"))
  clips = json.load(open(f"{root}/clips/index.json")) if os.path.exists(f"{root}/clips/index.json") else []
  info = json.load(open(f"{root}/clip_info.json")) if os.path.exists(f"{root}/clip_info.json") else {}
  by_route = {d["route"]: d for d in drives}
  builds = json.load(open(f"{root}/builds.json")) if os.path.exists(f"{root}/builds.json") else {}
  for d in drives:
    d["build"] = builds.get(d["route"])
    d["clips"] = []
    d["rpy"], d["height"] = (info.get(d["route"]) or {}).get("rpy"), (info.get(d["route"]) or {}).get("height")
  for cl in clips:
    d = by_route.get(cl["route"])
    if d:
      d["clips"].append(dict(file="clips/" + cl["file"], i0=round((cl["t"] - d["t0"]) / DT, 2), len=cl["len"]))

  meta = dict(dt=DT, sources=SOURCES, camera=dict(w=CAM_W, h=CAM_H, f=CAM_F), channels=CHANNELS, flags=FLAGS, drives=drives, events=events,
              steer_bins=STEER_BINS.tolist(), gap_bins=GAP_BINS.tolist(), stopgap_bins=STOPGAP_BINS.tolist(), decel_bins=DECEL_BINS.tolist(),
              go_bins=GO_BINS.tolist(), acc_bins=ACC_BINS.tolist(), jerk_bins=JERK_BINS.tolist(), newlead_bins=NEWLEAD_BINS.tolist(), acq_bins=np.round(np.arange(0, 10.0001, 0.5), 2).tolist(), bands=BANDS[:-1], diff_bins=DIFF_BINS.tolist(), dist_bins=DIST_BINS.tolist(), track_bins=TRACK_BINS.tolist())
  html = open(f"{HERE}/dashboard_template.html").read()
  # blobs first, so text inside the metadata can never be mistaken for the placeholder; the metadata holds strings read
  # from drive logs (alert text, branch names), so escape what could end the script element or a JavaScript line
  html = html.replace("<!--BLOBS-->", "\n".join(f'<script type="application/octet-stream" id="b{i}">{b}</script>' for i, b in enumerate(blobs)))
  safe = json.dumps(meta, separators=(",", ":")).replace("<", "\\u003c").replace("\u2028", "\\u2028").replace("\u2029", "\\u2029")
  html = html.replace("/*META*/null", safe)
  out_path = f"{root}/dashboard.html"
  open(out_path, "w").write(html)
  print(f"{out_path}: {len(drives)} drives, {len(events)} events, {os.path.getsize(out_path) / 1e6:.1f} MB")


if __name__ == "__main__":
  main()
