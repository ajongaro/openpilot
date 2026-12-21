#!/usr/bin/env python3
"""Compare the vision-only and radar replays from replay_drive.py.

usage: analyze.py RESULTS_DIR   (reads RESULTS_DIR/npz/*.npz, writes RESULTS_DIR/report.md + events.csv)

Thresholds were fixed before looking at the full results:
  less_braking : radar plan >= 0.5 m/s^2 less decel than vision, for >= 0.5 s, while closing on a vision
                 lead within 60 m (vRel < -0.5 m/s) or while vision wants >= 1 m/s^2 decel
  more_braking : radar plan >= 1.0 m/s^2 more decel than vision, for >= 0.3 s, while radar asks for <= -1.5
  radar_farther: radar-backed lead >= max(3 m, 20 %) farther than the vision lead while closing, >= 0.5 s
  phantom_lead : radar variant has a lead and vision has none while moving (> 1 m/s), >= 0.5 s
  radar_fault  : the radar interface reports canError or radarUnavailableTemporary (live: an alert)
"""
import sys, glob, os, csv
import numpy as np

DT = 0.05


def episodes(mask, min_len):
  """[(start, end)) index ranges where mask is true for at least min_len frames."""
  out, start = [], None
  for i, m in enumerate(np.append(mask, False)):
    if m and start is None:
      start = i
    elif not m and start is not None:
      if i - start >= min_len:
        out.append((start, i))
      start = None
  return out


def main():
  root = sys.argv[1]
  only_op_long = "--op-long" in sys.argv
  files = sorted(glob.glob(f"{root}/npz/*.npz"))
  if only_op_long:
    files = [f for f in files if bool(np.load(f)["op_long"])]
  tag = "_oplong" if only_op_long else ""
  events, per_drive = [], []
  tot = dict(frames=0, moving=0, engaged_moving=0, vis_lead=0, rad_backed=0, rad_has=0, fault=0, canerr=0,
             vis_hard=0, rad_hard=0, vis_fcw=0, rad_fcw=0, hard_eng_vis=0, hard_eng_rad=0)

  for f in files:
    route = os.path.basename(f)[:-4]
    z = np.load(f)
    d, cols = z["data"], list(z["cols"])
    c = lambda n: d[:, cols.index(n)]
    t = c("t") - c("t")[0]
    v = c("vEgo")
    moving = v > 1.0
    engaged = (c("longActive") == 1) & bool(z["op_long"])
    vis_a, rad_a = c("vis_aTarget"), c("rad_aTarget")
    diff = rad_a - vis_a
    vp, rp = c("vis_present") == 1, c("rad_present") == 1
    vd, vv, rd = c("vis_dRel"), c("vis_vRel"), c("rad_dRel")
    rad_backed = rp & (c("rad_radar") == 1)

    def add(kind, mask, min_s, metric):
      for s, e in episodes(mask, int(round(min_s / DT))):
        k = s + int(np.nanargmax(metric[s:e]))
        events.append(dict(kind=kind, route=route, t=round(t[s], 1), seg=int(t[s] // 60), sec=int(t[s] % 60),
                           dur=round((e - s) * DT, 2), v_kph=round(v[k] * 3.6), engaged=bool(engaged[s:e].any()),
                           vis_d=round(vd[k], 1), vis_vrel=round(vv[k], 1), rad_d=round(rd[k], 1),
                           vis_a=round(vis_a[k], 2), rad_a=round(rad_a[k], 2), peak=round(metric[k], 2)))

    closing = vp & (vd < 60) & (vv < -0.5)
    add("less_braking", moving & (diff >= 0.5) & (closing | (vis_a <= -1.0)), 0.5, diff)
    add("more_braking", moving & (diff <= -1.0) & (rad_a <= -1.5), 0.3, -diff)
    far = vp & rad_backed & (rd - vd >= np.maximum(3.0, 0.2 * vd)) & (vv < -0.5)
    add("radar_farther", moving & far, 0.5, rd - vd)
    # moving only: at a standstill the radar's near-range returns (garage, parking) are expected and harmless
    add("phantom_lead", moving & rp & ~vp, 0.5, np.nan_to_num(-rd, nan=-999))
    fault = (c("rad_canErr") == 1) | (c("rad_fault") == 1)
    add("radar_fault", fault, 0.05, fault.astype(float))

    n_mov = int(moving.sum())
    tot["frames"] += len(d); tot["moving"] += n_mov; tot["engaged_moving"] += int((moving & engaged).sum())
    tot["vis_lead"] += int((moving & vp).sum()); tot["rad_backed"] += int((moving & rad_backed).sum())
    tot["rad_has"] += int((moving & (c("rad_has") == 1)).sum())
    tot["fault"] += int((c("rad_fault") == 1).sum()); tot["canerr"] += int((c("rad_canErr") == 1).sum())
    tot["vis_hard"] += int((moving & (vis_a < -2)).sum()); tot["rad_hard"] += int((moving & (rad_a < -2)).sum())
    tot["hard_eng_vis"] += int((moving & engaged & (vis_a < -2)).sum()); tot["hard_eng_rad"] += int((moving & engaged & (rad_a < -2)).sum())
    tot["vis_fcw"] += len(episodes(c("vis_fcw") == 1, 1)); tot["rad_fcw"] += len(episodes(c("rad_fcw") == 1, 1))
    per_drive.append(dict(route=route, min=round(len(d) * DT / 60, 1), moving_min=round(n_mov * DT / 60, 1),
                          op_long=bool(z["op_long"]), engaged_min=round(int((moving & engaged).sum()) * DT / 60, 1),
                          radar_backed_pct=round(100 * (moving & rad_backed).sum() / max(1, (moving & vp).sum()), 1)))

  with open(f"{root}/events{tag}.csv", "w", newline="") as fh:
    if events:
      w = csv.DictWriter(fh, fieldnames=list(events[0])); w.writeheader(); w.writerows(events)

  hrs = tot["moving"] * DT / 3600
  kinds = ["less_braking", "more_braking", "radar_farther", "phantom_lead", "radar_fault"]
  L = [f"# Radar replay report{' (openpilot longitudinal drives only)' if only_op_long else ''}\n",
       f"{len(files)} drives, {tot['frames']*DT/3600:.1f} h logged, {hrs:.1f} h moving "
       f"({tot['engaged_moving']*DT/3600:.1f} h with openpilot longitudinal engaged).\n",
       "## Coverage\n",
       f"- Vision lead present while moving: {tot['vis_lead']*DT/3600:.2f} h",
       f"- ... of which radar-backed in the radar replay: {100*tot['rad_backed']/max(1,tot['vis_lead']):.1f} %",
       f"- Radar reported a target while moving: {100*tot['rad_has']/max(1,tot['moving']):.1f} % of moving time",
       f"- Radar fault frames (radarUnavailableTemporary): {tot['fault']}, CAN error frames: {tot['canerr']}\n",
       "## Planner\n",
       f"- Hard braking requests (< -2 m/s^2) while moving: vision {tot['vis_hard']*DT:.1f} s, radar {tot['rad_hard']*DT:.1f} s",
       f"- ... while engaged: vision {tot['hard_eng_vis']*DT:.1f} s, radar {tot['hard_eng_rad']*DT:.1f} s",
       f"- openpilot FCW episodes: vision {tot['vis_fcw']}, radar {tot['rad_fcw']}\n",
       "## Flagged episodes\n", "| kind | count | per moving hour | engaged |", "|---|---|---|---|"]
  for k in kinds:
    ev = [e for e in events if e["kind"] == k]
    L.append(f"| {k} | {len(ev)} | {len(ev)/max(hrs,1e-9):.2f} | {sum(e['engaged'] for e in ev)} |")
  for k in kinds:
    ev = sorted([e for e in events if e["kind"] == k], key=lambda e: -e["peak"])[:15]
    if not ev:
      continue
    L += [f"\n### {k} (worst {len(ev)})\n", "| route | seg:sec | dur s | kph | eng | vis d / vRel | rad d | vis a | rad a | peak |", "|---|---|---|---|---|---|---|---|---|---|"]
    for e in ev:
      L.append(f"| {e['route']} | {e['seg']}:{e['sec']:02d} | {e['dur']} | {e['v_kph']} | {'Y' if e['engaged'] else ''} | "
               f"{e['vis_d']} / {e['vis_vrel']} | {e['rad_d']} | {e['vis_a']} | {e['rad_a']} | {e['peak']} |")
  L += ["\n## Drives\n", "| route | min | moving | opLong | engaged | radar-backed % |", "|---|---|---|---|---|---|"]
  for p in per_drive:
    L.append(f"| {p['route']} | {p['min']} | {p['moving_min']} | {p['op_long']} | {p['engaged_min']} | {p['radar_backed_pct']} |")
  open(f"{root}/report{tag}.md", "w").write("\n".join(L) + "\n")
  print("\n".join(L[:22 + len(kinds)]))


if __name__ == "__main__":
  main()
