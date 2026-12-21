#!/usr/bin/env python3
"""What changed upstream between the build the car runs (stable) and the candidate build.

usage: whats_new.py [--repo OWNER/REPO] [--json]      needs the GitHub CLI (gh), logged in

Each prebuilt openpilot tree records the openpilot master commit it was made from in `git_src_commit`.
This reads that file on both branches, lists the openpilot commits in between and the opendbc commits
between the two submodule pointers, and sorts them by what they touch so the ones that matter on a
radar-ACC Toyota running openpilot longitudinal are first. It only reads; it changes nothing.
"""
import sys, json, base64, subprocess, re

STABLE, CANDIDATE = "nightly-dev-radar", "nightly-dev-radar-candidate"
PATCHED = {"opendbc/car/toyota/interface.py", "opendbc/car/toyota/radar_interface.py", "opendbc/car/toyota/values.py"}

# first match wins; (label, regex on the file path)
OPENPILOT_GROUPS = [
  ("Speed control and lead tracking", r"^selfdrive/controls/(radard|plannerd|lib/(longitudinal|lead|radar|drive_helpers|longcontrol))|^selfdrive/controls/(controlsd|lib/longcontrol)"),
  ("Driving model", r"^selfdrive/modeld/"),
  ("Steering control", r"^selfdrive/controls/lib/(lat|desire)|^selfdrive/locationd/(torqued|lagd)"),
  ("Engagement, alerts and driver monitoring", r"^selfdrive/(selfdrived|monitoring)/"),
  ("Car interface glue", r"^selfdrive/(car|pandad)/|^panda"),
  ("Device, OS and updater", r"^system/(hardware|updated|manager|loggerd|camerad)/|^launch_|^system/version"),
  ("Screen and sounds", r"^selfdrive/ui/|^system/ui/"),
]
OPENDBC_GROUPS = [
  ("Toyota", r"toyota|lexus"),
  ("Shared car code and safety", r"^opendbc/car/[^/]+\.py$|^opendbc/safety/(?!.*(modes|tests)/)|^opendbc/can/"),
]


def gh(path):
  out = subprocess.run(["gh", "api", path], capture_output=True, text=True)
  if out.returncode:
    raise SystemExit(f"gh api {path}: {out.stderr.strip()}")
  return json.loads(out.stdout)


def file_text(repo, path, ref):
  return base64.b64decode(gh(f"repos/{repo}/contents/{path}?ref={ref}")["content"]).decode()


def commits_between(repo, base, head):
  """Commits base..head, oldest first, each with the files it touched."""
  out, page = [], 1
  while True:
    cmp_ = gh(f"repos/{repo}/compare/{base}...{head}?per_page=100&page={page}")
    out += cmp_["commits"]
    if len(out) >= cmp_["total_commits"] or not cmp_["commits"]:
      break
    page += 1
  res = []
  for c in out:
    full = gh(f"repos/{repo}/commits/{c['sha']}")
    res.append(dict(sha=c["sha"][:9], title=c["commit"]["message"].split("\n")[0], date=c["commit"]["committer"]["date"][:10],
                    files=[f["filename"] for f in full.get("files", [])]))
  return res


def group(commits, groups):
  buckets = {g: [] for g, _ in groups}
  other = []
  for c in commits:
    for g, rx in groups:
      if any(re.search(rx, f) for f in c["files"]):
        buckets[g].append(c)
        break
    else:
      other.append(c)
  return buckets, other


def build_info(repo, branch):
  head = gh(f"repos/{repo}/commits/{branch}")
  src = file_text(repo, "git_src_commit", branch).strip()
  agnos = re.search(r'AGNOS_VERSION="([^"]+)"', file_text(repo, "launch_env.sh", branch))
  sub = gh(f"repos/commaai/openpilot/contents/opendbc_repo?ref={src}")
  return dict(branch=branch, commit=head["sha"], built=head["commit"]["committer"]["date"][:10], source=src,
              source_date=file_text(repo, "git_src_commit_date", branch).split()[1],
              agnos=agnos.group(1) if agnos else "?", opendbc=sub["sha"])


def main():
  args = sys.argv[1:]
  repo = args[args.index("--repo") + 1] if "--repo" in args else "ajongaro/openpilot"
  a, b = build_info(repo, STABLE), build_info(repo, CANDIDATE)
  res = dict(stable=a, candidate=b, openpilot=[], opendbc=[])
  if a["source"] != b["source"]:
    res["openpilot"] = commits_between("commaai/openpilot", a["source"], b["source"])
  if a["opendbc"] != b["opendbc"]:
    res["opendbc"] = commits_between("commaai/opendbc", a["opendbc"], b["opendbc"])
  if "--json" in args:
    print(json.dumps(res, indent=1))
    return

  print(f"Car runs (stable):  openpilot master {a['source'][:9]} of {a['source_date']}, AGNOS {a['agnos']}")
  print(f"Candidate:          openpilot master {b['source'][:9]} of {b['source_date']}, AGNOS {b['agnos']}   [{b['commit'][:9]}]")
  if a["commit"] == b["commit"] or (a["source"] == b["source"] and a["opendbc"] == b["opendbc"]):
    print("\nNo upstream changes: the candidate is the same code as stable.")
    return
  if a["agnos"] != b["agnos"]:
    print(f"\n!! AGNOS changes {a['agnos']} -> {b['agnos']}: the comma installs a new operating system with this build.")
  hits = [c for c in res["opendbc"] if PATCHED & set(c["files"])]
  if hits:
    print("\n!! opendbc commits touching files the radar patch also changes (the candidate still built, so the patch applied):")
    for c in hits:
      print(f"   {c['sha']} {c['title']}")

  def show(title, commits, groups, tail):
    buckets, other = group(commits, groups)
    print(f"\n## {title}: {len(commits)} commits")
    for g, _ in groups:
      if buckets[g]:
        print(f"\n{g} ({len(buckets[g])})")
        for c in buckets[g]:
          print(f"  {c['date']} {c['sha']} {c['title']}")
    if other:
      print(f"\n{tail} ({len(other)}): " + "; ".join(c["title"][:60] for c in other[:12]) + (" ..." if len(other) > 12 else ""))

  show("openpilot", res["openpilot"], OPENPILOT_GROUPS, "Tools, tests, docs and everything else")
  show("opendbc (car code)", res["opendbc"], OPENDBC_GROUPS, "Other car brands, tests and docs")


if __name__ == "__main__":
  main()
