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
| `nightly-dev-radar` | what the comma runs: upstream `nightly-dev` + the patch, rebuilt by the workflow |

## How it updates

`.github/workflows/build.yml` runs daily at 13:30 UTC and can also be started by hand (Actions → Run workflow):

1. It clones upstream `nightly-dev`, which is a prebuilt branch, so nothing gets compiled.
2. It applies `patches/opendbc-3860-ars510.diff` and checks that only the 4 expected files changed.
3. It runs opendbc's Toyota, car interface, platform, docs and FW fingerprint tests, and asserts that the RAV4 2022 / 2023
   get the radar both with and without alpha long.
4. If everything passes, it force-pushes `nightly-dev-radar`. If anything fails, the branch stays on the last good
   build and an issue is opened.

It skips the run when upstream and the patch haven't changed since the last build.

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
