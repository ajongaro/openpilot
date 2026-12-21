#!/usr/bin/env python3
"""Report on what openpilot and the car actually did (live logs from live_extract.py), plus how the
replayed vision and radar plans compare with Toyota's own ACC on stock-cruise drives.

usage: analyze_live.py RESULTS_DIR   (reads RESULTS_DIR/live/*.live.npz and RESULTS_DIR/npz/*.npz,
                                      writes RESULTS_DIR/report_live.md)
"""
import sys, glob, os
import numpy as np

DT = 0.05


def load(f):
  z = np.load(f)
  d, cols = z["data"], list(z["cols"])
  return z, (lambda n: d[:, cols.index(n)]), d


def rising(x):
  x = np.nan_to_num(x) > 0.5
  return np.where(x & ~np.r_[False, x[:-1]])[0]


def fmt(x, n=1):
  return "-" if x is None or (isinstance(x, float) and np.isnan(x)) else f"{x:.{n}f}"


def main():
  root = sys.argv[1]
  files = sorted(glob.glob(f"{root}/live/*.live.npz"))
  L = ["# Live drive report\n"]

  groups = {"radar": [], "camera": []}
  stock_files = []
  for f in files:
    z, c, d = load(f)
    if not bool(z["op_long"]):
      stock_files.append(f)
      continue
    radar_live = str(z["branch"]).endswith("radar") or np.nansum(c("lead_radar")) > 0
    groups["radar" if radar_live else "camera"].append(f)

  for name, fl in groups.items():
    L.append(f"## openpilot longitudinal, {'radar leads (live)' if name == 'radar' else 'camera-only leads'}: {len(fl)} drives\n")
    if not fl:
      L.append("No drives yet.\n")
      continue
    eng = fol = rad = hard = 0
    track = []
    over_brake, over_gas, fcws, faults = [], [], [], []
    for f in fl:
      z, c, d = load(f)
      route = os.path.basename(f).split(".")[0]
      t = c("t") - c("t")[0]
      v = c("vEgo")
      la = c("longActive") == 1
      mov = v > 1
      lead = c("lead_present") == 1
      eng += (la & mov).sum(); fol += (la & mov & lead).sum(); rad += (la & mov & lead & (c("lead_radar") == 1)).sum()
      hard += (la & mov & (c("accel_cmd") < -2)).sum()
      # actuator tracking: actual accel 0.3 s later vs the command, while engaged and moving
      k = 6
      m = (la & mov)[:-k]
      track += list(np.abs(c("aEgo")[k:][m] - c("accel_cmd")[:-k][m]))

      def ctx(i, kind):
        ttc = c("lead_d")[i] / -c("lead_vRel")[i] if lead[i] and c("lead_vRel")[i] < -0.1 else np.nan
        return dict(kind=kind, route=route, seg=int(t[i] // 60), sec=int(t[i] % 60), kph=v[i] * 3.6, lead_d=c("lead_d")[i],
                    vrel=c("lead_vRel")[i], ttc=ttc, cmd=c("accel_cmd")[max(0, i - 2)], radar=c("lead_radar")[i])
      for i in rising(c("brake")):
        if i > 0 and la[i - 1]:
          over_brake.append(ctx(i, "brake"))
      for i in rising(c("gas")):
        if i > 0 and la[i - 1] and mov[i]:
          over_gas.append(ctx(i, "gas"))
      for i in rising(np.maximum(np.nan_to_num(c("plan_fcw")), c("ev_fcw"))):
        fcws.append(ctx(i, "fcw"))
      for i in rising(c("ev_radarFault")):
        faults.append(ctx(i, "radarFault"))
    h = eng * DT / 3600
    L += [f"- Engaged and moving: {h:.2f} h; following a lead {fol*DT/3600:.2f} h, of which radar-backed {100*rad/max(1,fol):.0f} %",
          f"- Brake overrides while engaged: {len(over_brake)} ({len(over_brake)/max(h,1e-9):.1f}/h); with a lead closing (TTC < 6 s): "
          f"{sum(1 for e in over_brake if e['ttc'] < 6)}",
          f"- Gas overrides while engaged and moving: {len(over_gas)} ({len(over_gas)/max(h,1e-9):.1f}/h)",
          f"- openpilot FCW: {len(fcws)}; radar fault alerts: {len(faults)}",
          f"- Commanded braking harder than -2 m/s^2: {hard*DT:.1f} s",
          f"- Actuator tracking |aEgo(t+0.3 s) - command(t)|: median {np.median(track) if track else float('nan'):.2f}, "
          f"p95 {np.percentile(track, 95) if track else float('nan'):.2f} m/s^2\n"]
    ev = over_brake + fcws + faults
    if ev:
      L += ["| kind | route | seg:sec | kph | lead d | vRel | TTC s | cmd before | radar lead |", "|---|---|---|---|---|---|---|---|---|"]
      for e in sorted(ev, key=lambda e: (e["ttc"] if not np.isnan(e["ttc"]) else 99)):
        L.append(f"| {e['kind']} | {e['route']} | {e['seg']}:{e['sec']:02d} | {e['kph']:.0f} | {fmt(e['lead_d'])} | {fmt(e['vrel'])} | "
                 f"{fmt(e['ttc'])} | {fmt(e['cmd'], 2)} | {'Y' if e['radar'] == 1 else ''} |")
      L.append("")

  # Toyota's own events, every drive
  L.append("## Toyota PCS on any drive (stockAeb / stockFcw)\n")
  tev = []
  for f in files:
    z, c, d = load(f)
    t = c("t") - c("t")[0]
    route = os.path.basename(f).split(".")[0]
    for name in ("cs_stockAeb", "cs_stockFcw"):
      for i in rising(c(name)):
        w = slice(i, min(len(t), i + 60))
        tev.append(f"| {name[3:]} | {route} | {int(t[i]//60)}:{int(t[i]%60):02d} | {c('vEgo')[i]*3.6:.0f} | "
                   f"{c('aEgo')[w].min():+.1f} | {'Y' if c('brake')[max(0,i-10):i+10].max() > 0 else ''} | {'Y' if bool(z['op_long']) else ''} |")
  if tev:
    L += ["| event | route | seg:sec | kph | min aEgo next 3 s | driver braking | alpha long |", "|---|---|---|---|---|---|---|"] + tev + [""]
  else:
    L.append("None recorded.\n")

  # Toyota ACC vs the replayed plans, stock-cruise drives
  L.append("## Toyota ACC vs replayed plans (stock-cruise drives, ACC on, no pedals, lead present, moving)\n")
  err_v, err_r, onset = [], [], []
  n = 0
  for f in stock_files:
    route = os.path.basename(f).split(".")[0]
    rp = f"{root}/npz/{route}.npz"
    if not os.path.exists(rp):
      continue
    _, c, _ = load(f)
    _, r, _ = load(rp)
    idx = np.searchsorted(r("t"), c("t"))
    ok = (idx < len(r("t")))
    idx = np.clip(idx, 0, len(r("t")) - 1)
    ok &= np.abs(r("t")[idx] - c("t")) < 0.02
    m = ok & (c("cruise_on") == 1) & (c("brake") == 0) & (c("gas") == 0) & (c("vEgo") > 1) & (r("vis_present")[idx] == 1)
    k = 6  # compare the plan with the car's accel 0.3 s later
    m2 = m[:-k]
    a_car = c("aEgo")[k:][m2]
    err_v += list(r("vis_aTarget")[idx][:-k][m2] - a_car)
    err_r += list(r("rad_aTarget")[idx][:-k][m2] - a_car)
    n += m2.sum()
    # braking onsets: the car (Toyota ACC) starts braking past -1 m/s^2
    for i in rising(m.astype(float) * (c("aEgo") < -1.0)):
      j0 = max(0, i - 60)
      def first(x):
        w = np.where(x[j0:i + 20] < -1.0)[0]
        return (j0 + w[0] - i) * DT if len(w) else np.nan
      onset.append((first(r("vis_aTarget")[idx]), first(r("rad_aTarget")[idx])))
  if n:
    ev_, er_ = np.array(err_v), np.array(err_r)
    on = np.array(onset)
    L += [f"- {n*DT/3600:.2f} h compared. Plan minus Toyota's actual accel (0.3 s later): "
          f"vision RMS {np.sqrt(np.mean(ev_**2)):.2f}, bias {np.mean(ev_):+.2f}; radar RMS {np.sqrt(np.mean(er_**2)):.2f}, bias {np.mean(er_):+.2f} m/s^2",
          f"- Toyota braking onsets (< -1 m/s^2): {len(on)}. Plan reached -1 m/s^2 within 3 s before to 1 s after: "
          f"vision {np.sum(~np.isnan(on[:,0]))}, radar {np.sum(~np.isnan(on[:,1]))}; median lead time vs the car: "
          f"vision {np.nanmedian(-on[:,0]):.2f} s, radar {np.nanmedian(-on[:,1]):.2f} s (positive = plan earlier)\n"]
  else:
    L.append("No overlapping replay data.\n")

  open(f"{root}/report_live.md", "w").write("\n".join(L) + "\n")
  print("\n".join(L))


if __name__ == "__main__":
  main()
