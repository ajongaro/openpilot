#!/usr/bin/env python3
"""Decode the radar's full object list from frames copied out by can_extract.py.

usage: radar_objects.py RESULTS_DIR [--all]

Reads RESULTS_DIR/can/ROUTE.can.npz and, for each drive not yet done (or every drive with --all), writes to RESULTS_DIR/objects/:
  ROUTE.npz   one row per tracked object per radar cycle (about 60 ms), every decoded field used here
  ROUTE.json  summary numbers and events for the dashboard
  ROUTE.bin   the objects near the car, packed for the dashboard's bird's-eye view
The decoding is done by the `ars510` package in third_party/ars510_radar (see SOURCE.md there).
"""
import sys, os, glob, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, f"{HERE}/third_party/ars510_radar")
from ars510.constants import ID80_ADDR, RADAR_BUS, TOYOTA_SPEED_ADDR, TOYOTA_KINEMATICS_ADDR, ACC_TARGET_POS_ADDR
from ars510.interface import parse_toyota_speed_mps, parse_toyota_yaw_rate, B4_TO_VEGO
from ars510.objects import decode_native_slot
from ars510.record import id80_crc_ok, occupied_slots
from ars510.support import parse_acc_target_position
from ars510.tracks import NativeTrackIdAssigner
from ars510.transport import Id80RecordAssembler

VERSION = 1
DT = 0.05
COLS = ["t", "slot", "track", "age", "d", "y", "v_ground", "v_ego", "yaw", "movement", "cls", "lane", "w_ego", "crossing",
        "existence", "camera", "predicted", "width", "length", "acc_d", "acc_y"]
CLASSES = {1: "unclassified", 2: "car", 3: "large vehicle", 4: "pedestrian", 5: "unclassified", 6: "two-wheeler"}
ACQ_BINS = np.round(np.arange(0, 10.0001, 0.5), 2)   # seconds the object list had a car before Toyota's cruise picked it
NAN = float("nan")


def decode(path):
  z = np.load(path)
  asm, ids, rows = Id80RecordAssembler(), NativeTrackIdAssigner(), []
  v_ego = yaw = acc_d = acc_y = NAN
  bad = 0
  for t, bus, addr, data in zip(z["t"], z["bus"], z["addr"], z["data"]):
    data = data.tobytes()
    if bus == 0 and addr == TOYOTA_SPEED_ADDR:
      v = parse_toyota_speed_mps(data)
      v_ego = v * B4_TO_VEGO if v is not None else v_ego
    elif bus == 0 and addr == TOYOTA_KINEMATICS_ADDR:
      w = parse_toyota_yaw_rate(data)
      yaw = w if w is not None else yaw
    elif bus == RADAR_BUS and addr == ACC_TARGET_POS_ADDR:
      p = parse_acc_target_position(data) if data[2:] != bytes.fromhex("003E80000000") else None
      acc_d, acc_y = (p[0], p[1]) if p is not None else (NAN, NAN)
    elif bus == RADAR_BUS and addr == ID80_ADDR:
      rec = asm.push(float(t), data)
      if rec is None:
        continue
      if not id80_crc_ok(rec.payload):
        bad += 1
        continue
      for slot, seg in occupied_slots(rec.payload):
        o = decode_native_slot(slot, seg)
        tid = ids.update(rec.time_s, slot, o.age)
        if not (o.geometry_valid and o.lateral_valid):
          continue
        rows.append((rec.time_s, slot, tid, o.age, o.d_rel, o.y_rel, o.v_long_ground, v_ego, yaw, o.movement_code or 0, o.object_class or 0,
                     o.raw_weight_state128 or 0, (o.raw_weights148 or (0, 0, 0))[2], o.lane_crossing_code or 0, o.existence_pct or 0,
                     o.camera_assoc or 0, int(o.predicted), o.width_m or 0, o.length_m or 0, acc_d, acc_y))
  return np.array(rows, float).reshape(-1, len(COLS)), bad


def summarize(X):
  c = lambda n: X[:, COLS.index(n)]
  t, tid, d, y, vg, ve = c("t"), c("track"), c("d"), c("y"), c("v_ground"), c("v_ego")
  out = dict(version=VERSION, secs=round(float(t[-1] - t[0]), 1), classes={}, acq=[0] * (len(ACQ_BINS) - 1), acq_n=0, acq_unmatched=0,
             still=0, still_cam=0, events=[])
  for k in np.unique(tid):
    m = tid == k
    if m.sum() >= 17:   # tracked for a second or more
      name = CLASSES.get(int(np.median(c("cls")[m])), "unclassified")
      out["classes"][name] = out["classes"].get(name, 0) + 1
  # how long the object list already had a car when Toyota's cruise picked it as its target (above 29 km/h)
  ct, ci = np.unique(t, return_index=True)
  a, al, v, have, last, leads = c("acc_d")[ci], c("acc_y")[ci], ve[ci], np.isfinite(c("acc_d")[ci]), -99.0, []
  for j in range(17, len(ct)):
    if not have[j] or not v[j] >= 8 or ct[j] - last < 3:
      continue
    prev = have[j - 17:j]
    if prev.any() and not (have[j - 1] and a[j - 1] - a[j] >= 8):
      continue
    last = ct[j]
    cand = np.flatnonzero((t == ct[j]) & (np.abs(d - a[j]) <= max(4, 0.15 * a[j])) & (np.abs(y - al[j]) <= 1.5))
    if not len(cand):
      out["acq_unmatched"] += 1
      continue
    i = cand[np.argmin(np.abs(d[cand] - a[j]))]
    leads.append(float(ct[j] - t[tid == tid[i]][0]))
  out["acq_n"] = len(leads)
  out["acq"] = np.histogram(np.clip(leads, 0, ACQ_BINS[-1] - 1e-6), ACQ_BINS)[0].tolist()
  # standing objects close to the path the car was on (constant curvature from yaw rate), while moving above 29 km/h
  path = y - (c("yaw") / np.maximum(ve, 2)) * d ** 2 / 2
  m = (ve > 8) & (np.abs(vg) < 1) & (np.abs(path) < 1.2) & (d < 60) & (c("existence") >= 90) & (c("age") >= 20)
  for k in np.unique(tid[m]):
    mk = m & (tid == k)
    if mk.sum() < 10:
      continue
    cam = bool(c("camera")[mk].max() > 0)
    name = CLASSES.get(int(np.median(c("cls")[mk])), "unclassified")
    out["still"] += 1
    out["still_cam"] += int(cam and name in ("car", "large vehicle"))
    i = np.flatnonzero(mk)[0]
    out["events"].append(dict(t=float(t[i]), kph=round(float(ve[i]) * 3.6), d=round(float(d[i]), 1),
                              why=f"{name}, first in the path at {d[i]:.0f} m, " + ("the car's camera saw it too" if cam else "radar only")))
  return out


def pack(X, t0, n):
  """int16 rows for the bird's-eye view: frames since the previous row, d and y in cm, closing speed in cm/s, flags, track."""
  c = lambda k: X[:, COLS.index(k)]
  keep = (c("existence") >= 50) & (c("age") >= 3) & (c("d") <= 165) & (np.abs(c("y")) <= 12)
  frame = np.round((c("t") - t0) / DT).astype(int)
  keep &= (frame >= 0) & (frame < n)
  X, frame = X[keep], frame[keep]
  c = lambda k: X[:, COLS.index(k)]
  vrel = c("v_ground") - c("v_ego")
  still = (np.abs(c("v_ground")) < 1).astype(int)
  meta = (c("cls").astype(int) & 7) | (still << 3) | ((c("lane") == 3).astype(int) << 4) | ((c("camera") > 0).astype(int) << 5)
  out = np.empty((len(X), 6), np.int16)
  out[:, 0] = np.clip(np.diff(frame, prepend=0), 0, 32767)
  out[:, 1], out[:, 2] = np.round(c("d") * 100), np.round(c("y") * 100)
  out[:, 3] = np.where(np.isfinite(vrel), np.clip(np.round(vrel * 100), -32767, 32767), -32768)
  out[:, 4], out[:, 5] = meta, c("track") % 30000
  return out.astype("<i2").tobytes()


if __name__ == "__main__":
  root = sys.argv[1]
  os.makedirs(f"{root}/objects", exist_ok=True)
  for f in sorted(glob.glob(f"{root}/can/*.can.npz")):
    route = os.path.basename(f)[:-8]
    js = f"{root}/objects/{route}.json"
    if "--all" not in sys.argv and os.path.exists(js) and json.load(open(js)).get("version") == VERSION:
      continue
    if not os.path.exists(f"{root}/npz/{route}.npz"):
      continue
    X, bad = decode(f)
    if not len(X):
      print(f"{route}: no radar objects in the log"); continue
    np.savez_compressed(f"{root}/objects/{route}.npz", data=X, cols=COLS)
    rt = np.load(f"{root}/npz/{route}.npz")
    rt = rt["data"][:, list(rt["cols"]).index("t")]
    open(f"{root}/objects/{route}.bin", "wb").write(pack(X, float(rt[0]), len(rt)))
    s = summarize(X)
    json.dump(s, open(js, "w"))
    print(f"{route}: {s['secs']:.0f} s, {sum(s['classes'].values())} objects, {s['acq_n']} cruise pick-ups, {s['still']} standing in path, {bad} bad checksums", flush=True)
