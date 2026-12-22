# Stop the radar eval workers (replay and live extraction) if the car battery sags. Exits when the workers are gone.
import subprocess, time
import openpilot.cereal.messaging as messaging
LIMIT_V = 12.1
sm = messaging.SubMaster(["peripheralState"])
lpf = None
while subprocess.run(["pgrep", "-f", "python (replay_drive|live_extract|can_extract).py"], capture_output=True).returncode == 0:
  sm.update(1000)
  if sm.updated["peripheralState"] and sm["peripheralState"].voltage > 5000:
    v = sm["peripheralState"].voltage / 1000
    lpf = v if lpf is None else lpf + 0.05 * (v - lpf)
    if lpf < LIMIT_V:
      print(time.strftime("%H:%M:%S"), f"battery {lpf:.2f} V < {LIMIT_V} V: stopping replay", flush=True)
      subprocess.run(["pkill", "-f", "python (replay_drive|live_extract|can_extract).py"])
      break
    if int(time.time()) % 300 < 1:
      print(time.strftime("%H:%M:%S"), f"battery {lpf:.2f} V", flush=True)
