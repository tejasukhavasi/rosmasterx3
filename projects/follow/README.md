# Follow

The robot follows a person or thing you choose, keeps its distance and doesn't
bump into anything. There are two generations:

1. **Follow bot** (`robot/`) runs entirely on the robot. Tap something in the video
   on its web page and press GO.
2. **v0** ([design](architecture/architecture.svg)) adds the Mac: you say "follow the
   person in ...", the Mac finds and tracks them, the robot keeps itself safe. So
   far the tracker exists and works on recordings; nothing of it drives the robot.

## Run it

```bash
tools/pi.sh run          # then open http://<robot>:6501. Ctrl+C stops the robot
tools/pi.sh              # every command
```

Put `PI=pi@<address>` in front if `yahboom.local` isn't found.

Replay a recording through the v0 tracker, and score it:

```bash
.venv/bin/python projects/follow/mac/replay.py pi_reports/rec-130221 "the person in the pink t-shirt" --truth A
.venv/bin/python projects/follow/mac/evaluate.py pi_reports/rec-130221 colour
```

## What is where

| Path | What |
|---|---|
| `robot/follow_bot.py` | Vision, control loop and web page of the follow bot |
| `robot/lidar.py`, `orbbec_camera.py`, `detector.py` | Lidar, colour + depth camera, optional YOLO person finder |
| `mac/people_finder.*`, `vlm.py` | Finding people (Apple Vision), telling them apart (Qwen) |
| `mac/tracker.py` | Holding on to one person among several |
| `mac/lidar_align.py` | Which way the lidar points, compared with the depth camera |
| `mac/replay.py`, `evaluate.py` | Trying the tracker on recordings |
| `tools/record.py`, `lidar_calibrate.py`, `stop_test.py` | Run on the robot through `pi.sh`: record, calibrate, measure stopping distance |
| `tools/*_bench.*` | Speed and accuracy of Qwen and Apple Vision on this Mac |
| `architecture/` | The v0 design. Edit the YAML, raise `version`, then run `tools/draw_architecture.py` |
| `NOTES.md` | Findings, known problems, hardware notes, camera stool design |
