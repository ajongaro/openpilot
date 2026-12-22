#!/usr/bin/env python3
"""Cut a short dashcam clip around every dashboard event, for the camera overlay in the dashboard.

usage: make_clips.py RESULTS_DIR [HOST] [--offline]   (HOST defaults to comma@10.8.18.140; the car must be parked)

Run build_dashboard.py first (it writes clip_plan.json), then this, then build_dashboard.py again. This copies
only the low-res qcamera.ts segments it needs from the comma into RESULTS_DIR/video/, and writes
RESULTS_DIR/clips/*.mp4 plus clips/index.json. Existing clips are kept, and the copy resumes where it stopped,
so it is safe to rerun. --offline cuts clips from the video already copied without contacting the comma.
"""
import sys, os, json, subprocess

PAD = 15.0   # seconds of video before and after each event
HERE = os.path.dirname(os.path.abspath(__file__))


def main():
  args = [a for a in sys.argv[1:] if a != "--offline"]
  offline = "--offline" in sys.argv   # cut clips from the video already copied, without contacting the comma
  root = args[0]
  host = args[1] if len(args) > 1 else "comma@10.8.18.140"
  plan = json.load(open(f"{root}/clip_plan.json"))
  routes = sorted({e["route"] for e in plan})
  ssh = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", host]

  if offline:
    info = json.load(open(f"{root}/clip_info.json"))
  else:
    subprocess.run(["scp", "-q", f"{HERE}/clip_info.py", f"{host}:/data/tmp/radar-eval/"], check=True)
    info = json.loads(subprocess.run(ssh + ["cd /data/tmp/radar-eval && PYTHONPATH=/data/openpilot nice /usr/local/venv/bin/python clip_info.py " + " ".join(routes)],
                                     check=True, capture_output=True, text=True).stdout)
    json.dump(info, open(f"{root}/clip_info.json", "w"))

  # merge overlapping windows per drive, then find the segments each window needs
  clips = []
  for route in routes:
    segs = sorted((v[0], v[0] + v[1] / 20, int(k)) for k, v in info[route]["segs"].items())
    wins = sorted((e["t"] - PAD, e["t"] + e["dur"] + PAD) for e in plan if e["route"] == route)
    merged = []
    for a, b in wins:
      if merged and a <= merged[-1][1]:
        merged[-1][1] = max(merged[-1][1], b)
      else:
        merged.append([a, b])
    for a, b in merged:
      need = [s for s in segs if s[1] > a and s[0] < b]
      if not need:
        continue
      a, b = max(a, need[0][0]), min(b, need[-1][1])
      clips.append(dict(route=route, t=a, len=round(b - a, 2), segs=[s[2] for s in need], offset=a - need[0][0],
                        file=f"{route}_{int(round(a * 10))}.mp4"))

  os.makedirs(f"{root}/video", exist_ok=True)
  os.makedirs(f"{root}/clips", exist_ok=True)
  todo = [c for c in clips if not os.path.exists(f"{root}/clips/{c['file']}")]
  want = sorted({f"{c['route']}--{s}/qcamera.ts" for c in todo for s in c["segs"]})
  if want and not offline:
    print(f"copying up to {len(want)} video segments from {host}")
    for attempt in range(5):
      r = subprocess.run(["rsync", "-a", "--timeout=30",   # no --partial: a cut-off copy must not leave a short file behind
                           "--files-from=-", f"{host}:/data/media/0/realdata/", f"{root}/video/"],
                         input="\n".join(want), text=True)
      if r.returncode == 0:
        break
  for c in todo:
    srcs = [f"{root}/video/{c['route']}--{s}/qcamera.ts" for s in c["segs"]]
    if not all(os.path.exists(s) for s in srcs):
      continue
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", "concat:" + "|".join(srcs), "-ss", f"{c['offset']:.3f}", "-t", str(c["len"]),
                    "-vf", "fps=20", "-an", "-c:v", "libx264", "-preset", "veryfast", "-crf", "27", "-g", "10", "-pix_fmt", "yuv420p",
                    "-movflags", "+faststart", f"{root}/clips/{c['file']}"], check=True)
  # the copied segments are only needed until their clips exist
  cut = {c["file"] for c in clips if os.path.exists(f"{root}/clips/{c['file']}")}
  keep = {(c["route"], s) for c in clips if c["file"] not in cut for s in c["segs"]}
  for c in clips:
    for s in c["segs"]:
      d = f"{root}/video/{c['route']}--{s}"
      if (c["route"], s) not in keep and os.path.exists(f"{d}/qcamera.ts"):
        os.remove(f"{d}/qcamera.ts")
        os.rmdir(d)
  done = [dict(route=c["route"], t=c["t"], len=c["len"], file=c["file"]) for c in clips if os.path.exists(f"{root}/clips/{c['file']}")]
  json.dump(done, open(f"{root}/clips/index.json", "w"))
  print(f"{len(done)} clips, {sum(os.path.getsize(f'{root}/clips/' + c['file']) for c in done) / 1e6:.0f} MB")


if __name__ == "__main__":
  main()
