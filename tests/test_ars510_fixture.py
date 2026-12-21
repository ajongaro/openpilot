#!/usr/bin/env python3
"""Regression test: decode a scrubbed real-drive ARS510 fixture with the Toyota RadarInterface
and compare with the saved output. Fails if a change upstream or to the patch alters decoding.

usage: PYTHONPATH=<openpilot>/opendbc_repo python tests/test_ars510_fixture.py
"""
import gzip, json, os, sys
from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR

HERE = os.path.dirname(os.path.abspath(__file__))
TOL = 1e-3


def main():
  fixture = json.load(gzip.open(f"{HERE}/fixtures/ars510_fixture.json.gz", "rt"))
  expected = json.load(gzip.open(f"{HERE}/fixtures/ars510_expected.json.gz", "rt"))

  CP = CarInterface.get_params(CAR.TOYOTA_RAV4_TSS2_2023, gen_empty_fingerprint(), [], True, False, False)
  assert not CP.radarUnavailable, "RAV4 2023 should have the radar enabled"
  RI = CarInterface.RadarInterface(CP)

  out = []
  for gi, (t_us, frames) in enumerate(fixture["groups"]):
    rd = RI.update([(t_us * 1000 + 10**9, [CanData(a, bytes.fromhex(d), 1) for a, d in frames])])
    if rd is None:
      continue
    out.append(dict(g=gi, pts=[[int(p.trackId), float(p.dRel), float(p.yRel), float(p.vRel)] for p in rd.points],
                    canError=bool(rd.errors.canError), fault=bool(rd.errors.radarUnavailableTemporary)))

  if len(out) != len(expected):
    sys.exit(f"FAIL: {len(out)} radar reports, expected {len(expected)}")
  for i, (a, b) in enumerate(zip(out, expected)):
    same = (a["g"] == b["g"] and a["canError"] == b["canError"] and a["fault"] == b["fault"] and len(a["pts"]) == len(b["pts"])
            and all(pa[0] == pb[0] and all(abs(x - y) <= TOL for x, y in zip(pa[1:], pb[1:])) for pa, pb in zip(a["pts"], b["pts"])))
    if not same:
      sys.exit(f"FAIL at report {i}: got {a}, expected {b}")
  n_pts = sum(1 for r in out if r["pts"])
  if n_pts == 0:
    sys.exit("FAIL: no radar targets decoded")
  print(f"ARS510 fixture OK: {len(out)} radar reports, {n_pts} with a target, all match")


if __name__ == "__main__":
  main()
