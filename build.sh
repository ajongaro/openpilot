#!/usr/bin/env bash
# Apply the radar patch to an openpilot nightly-dev checkout and run opendbc's Toyota tests.
# Usage: build.sh <openpilot checkout> <python with test deps>
# Leaves the patched tree uncommitted; the caller commits it.
set -euo pipefail

OP="$(cd "${1:?openpilot checkout}" && pwd)"
PY=${2:-python3}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PATCH="$HERE/patches/opendbc-3860-ars510.diff"

cd "$OP"
[ -f prebuilt ] || { echo "not a prebuilt branch (no ./prebuilt): refusing"; exit 1; }
[ -d opendbc_repo/opendbc ] || { echo "opendbc_repo is not vendored in this tree"; exit 1; }

git apply --directory=opendbc_repo "$PATCH"

# The patch must touch exactly these files and nothing else
expected=$'opendbc_repo/opendbc/car/toyota/interface.py\nopendbc_repo/opendbc/car/toyota/radar_interface.py\nopendbc_repo/opendbc/car/toyota/values.py\nopendbc_repo/opendbc/dbc/toyota_tss2_ars510.dbc'
actual=$(git status --porcelain | awk '{print $2}' | sort)
if [ "$actual" != "$expected" ]; then
  echo "unexpected changed files:"; echo "$actual"; exit 1
fi

cd opendbc_repo
"$PY" -m pytest -q -n auto -p no:cacheprovider \
  opendbc/car/toyota/tests \
  opendbc/car/tests/test_car_interfaces.py \
  opendbc/car/tests/test_platform_configs.py \
  opendbc/car/tests/test_docs.py \
  opendbc/car/tests/test_fw_fingerprint.py

# The RAV4 2022 and 2023-25 must come out with the radar enabled
"$PY" - <<'PY'
from opendbc.car import gen_empty_fingerprint
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR
for car in (CAR.TOYOTA_RAV4_TSS2_2022, CAR.TOYOTA_RAV4_TSS2_2023):
  for alpha in (False, True):
    CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], alpha, False, False)
    assert not CP.radarUnavailable, (car, alpha)
    assert CP.openpilotLongitudinalControl == alpha, (car, alpha)
    CarInterface.RadarInterface(CP)
print("RAV4 radar-ACC params OK")
PY

# Real-drive regression: a scrubbed ARS510 fixture must still decode exactly as recorded
FIXTURE_TEST="$HERE/tests/test_ars510_fixture.py"
if [ -f "$HERE/tests/fixtures/ars510_fixture.json.gz" ]; then
  PYTHONPATH="$OP/opendbc_repo" "$PY" "$FIXTURE_TEST"
fi
