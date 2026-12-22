# nightly-dev-radar

This is comma's openpilot `nightly-dev` with the Continental ARS510 radar decoder from
[commaai/opendbc#3860](https://github.com/commaai/opendbc/pull/3860) added. It's for the radar-ACC Toyotas:
RAV4 / RAV4 Hybrid 2022-25, C-HR TSS2 and Yaris.

With alpha longitudinal on, openpilot silences the radar's output to the car. The radar keeps sending the
target its own ACC follows on its private bus (bus 1), and this patch passes that target to openpilot as a radar
lead. Without the patch, these cars get leads from the camera only.

**Stock AEB / Pre-Collision is still off under alpha longitudinal.** This patch only reads the radar. Getting AEB
back needs a radar CAN filter board, and that support is not in this branch.

## Branches

| branch | what |
|---|---|
| `radar-tools` (default) | this README, the pinned patch, `build.sh`, the nightly workflow |
| `nightly-dev-radar` | **stable**: what the comma runs. Moves only when a candidate is promoted by hand |
| `nightly-dev-radar-candidate` | **candidate**: upstream `nightly-dev` + the patch, rebuilt daily by the workflow. The comma does not follow it |

## How it updates

`.github/workflows/build.yml` runs daily at 13:30 UTC and can also be started by hand (Actions → Run workflow):

1. It clones upstream `nightly-dev`, which is a prebuilt branch, so nothing gets compiled.
2. It applies `patches/opendbc-3860-ars510.diff` and checks that only the 4 expected files changed.
3. It runs opendbc's Toyota, car interface, platform, docs and FW fingerprint tests, and asserts that the RAV4 2022 / 2023
   get the radar both with and without alpha long.
4. If everything passes, it force-pushes `nightly-dev-radar-candidate`. If anything fails, the candidate stays on its
   last good build and an issue is opened. The stable branch is never touched by this workflow.

It skips the run when upstream and the patch haven't changed since the last build.

## Updating the car

The comma downloads whatever its branch points at and installs it at its next restart, without asking. So the branch
it follows (`nightly-dev-radar`) stays put until you decide:

```bash
./whats_new.py                                   # what changed upstream between stable and the candidate
gh workflow run promote.yml -R ajongaro/openpilot -f expect=<candidate commit from the first line of whats_new>
```

`whats_new.py` lists the openpilot and opendbc commits between the two builds, grouped so the ones that matter on a
radar-ACC Toyota with openpilot longitudinal come first (speed control, driving model, Toyota car code), and flags an
AGNOS change or upstream edits to the files the patch touches. `promote.yml` moves the stable branch to the candidate
and prints the command that moves it back. The comma then picks the build up while parked on Wi-Fi.

The patch is **pinned** to PR head `dcd0fd01635996c707bf507f7dc5344b9d3cd824`. New PR commits are not picked up
automatically. To update it, run:

```bash
gh pr diff 3860 -R commaai/opendbc > patches/opendbc-3860-ars510.diff
```

Then review the diff and commit it. Once #3860 is merged upstream, `git apply` will fail. That issue is the signal to retire
the patch and go back to plain `nightly-dev`.

## Install on the comma

With the comma offroad:

```bash
ssh comma@<comma-ip>
cd /data/openpilot && git remote set-url origin https://github.com/ajongaro/openpilot.git
```

Then set Settings → Software → target branch to `nightly-dev-radar`, check for an update, and reboot once it is downloaded.

To go back, point origin at `https://github.com/commaai/openpilot.git` and pick `nightly-dev` again.

Don't run `git status` (or other git commands that write) in `/data/openpilot` while an update is staged. If
`.git` changes, the launcher treats the tree as local development and skips installing the update.

## Evaluation on recorded drives

`eval/run.sh` refreshes everything with one command (car parked, comma reachable):

1. It replays each new drive on the comma through openpilot's real radard and longitudinal planner twice,
   camera-only and with the radar patch (`eval/replay_drive.py`, 3 workers).
2. It extracts what openpilot and the car actually did on each drive (`eval/live_extract.py`).
3. It copies the results back and writes three reports into `eval/results/` (gitignored, since they contain drive data):
   - `report.md`: camera vs radar plans over all drives, with flagged moments to check
   - `report_oplong.md`: the same, for drives with openpilot longitudinal only
   - `report_live.md`: real driving, covering brake and gas overrides while engaged, FCWs, radar faults, Toyota PCS
     events, actuator tracking, and how both plans compare with Toyota's own ACC

The workers resume where they left off. They stop if the car goes onroad, and `eval/battery_guard.py` stops them
if the car battery drops below 12.1 V. To watch progress:
`ssh comma@<comma-ip> 'tail -f /data/tmp/radar-eval/run_w*.log /data/tmp/radar-eval/live.log'`

## Regression test

`tests/test_ars510_fixture.py` decodes a scrubbed two-minute real-drive fixture and checks it against the saved output.
`build.sh` runs it on every nightly build, so an upstream change that alters decoding fails the build instead of
quietly falling back to camera-only. `tests/make_fixture.py` cuts a fixture from a drive on the comma. It keeps only
the radar's bus-1 ACC-target and event-state frames, re-encoded from their DBC signals, with times rebased to zero.
It refuses to write the fixture if scrubbing changes the decoder output.

## Dashboard (Commalytics)

`eval/build_dashboard.py eval/results` writes `eval/results/dashboard.html`, one page for exploring every drive.
`eval/run.sh` rebuilds it after each evaluation. It has five views:

- **Overview**: totals, driving by day, where openpilot is used by speed, every drive at a glance, and a comparison
  by software build.
- **Drives**: a per-drive inspector at the full 20 Hz with dashcam clips, the camera-only and camera + radar leads
  drawn on the video, a bird's-eye view, and the events of each drive.
- **Driving**: stops, following gap, comfort, steering, and what set the speed plan.
- **Takeovers**: disengagements and overrides, with takeovers made for a turn counted separately.
- **Radar**: the radar replay against the camera replay, which sensor reported a new car first, and the radar's
  full object list.

The drive data is embedded in the page. Dashcam clips and the radar object list sit next to it in
`eval/results/clips/` and `eval/results/objects/` and are fetched when a drive is opened. Like the rest of
`eval/results/`, they are not committed.

`eval/make_clips.py eval/results` copies the low-res dashcam segments around each event from the comma and cuts
30 s clips; rebuild the dashboard afterwards.

### The radar's full object list

The decoder on the car uses only the one target Toyota's cruise has picked. The radar also sends a list of every
object it tracks. To look at that list without changing anything on the car:

- `eval/can_extract.py` runs on the comma and copies the radar's raw frames out of a drive's logs. It only reads.
  `eval/run.sh` runs it for drives whose full logs are still on the device.
- `eval/radar_objects.py eval/results` decodes those frames with the `ars510` package from
  [ds-sebastian/ars510-radar](https://github.com/ds-sebastian/ars510-radar), copied unchanged into
  `eval/third_party/ars510_radar` (MIT; see `SOURCE.md` there for the commit).

The dashboard then shows the tracked objects in the bird's-eye view and, in the Radar view, how much earlier the
list had a car than Toyota's cruise and how often a standing object sat in the car's path.

`eval/deploy.sh` publishes the page, clips and object data to the home server (LAN only).
