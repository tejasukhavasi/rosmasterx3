# Follow

The robot follows a person or thing you choose, keeps its distance and doesn't
bump into anything. There are two generations:

1. **Follow bot** (`robot/`) runs entirely on the robot. Tap something in the video
   on its web page and press GO.
2. **v0** ([design](architecture/architecture.svg)) adds the Mac: you say "follow the
   person in ...", the Mac finds and tracks them, the robot keeps itself safe. It
   follows someone across a room (0.5 m/s so far), and often loses them round corners
   (`tools/pi.sh follow`).

**It can't see stairs going down.** Block them off before pressing GO. Everything else that is
wrong or missing is in [BUGS.md](BUGS.md).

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
| `robot/safety.py`, `obstacles.py`, `hub.py` | v0: the only program that drives, what it steers clear of, and the camera feed |
| `robot/link.py`, `mac/live.py` | v0: the live link, and the page where you watch and say who to follow (`tools/pi.sh live`) |
| `robot/planner.py` | v0: map of the room, routes, and where someone out of sight can be |
| `robot/hand.py`, `mac/drive.py`, `mac/drive.html` | You drive with this Mac's keys, seeing only what the robot senses, also from above (`tools/pi.sh drive`, or `drive-locked`) |
| `robot/xbox.py`, `tools/xbox_run.sh`, `tools/xbox_pair.sh` | You drive with an Xbox controller beside the robot, without Mac or Wi-Fi (`tools/pi.sh xbox-pair` once, then `xbox` or `xbox-locked`) |
| `mac/feed.py` | The Mac's end of the live link, shared by both pages |
| `robot/recorder.py`, `tools/playback.py` | Every drive recorded whole on the robot, and on the Mac: is it whole, the same through today's planner, a video |
| `robot/follow.py` | v0: how to move: face them, keep the distance, look for them (`tools/pi.sh follow`) |
| `tools/follow_check.py`, `follow_sim.py` | v0: GO and Stop on the robot with the wheels locked, following in simulated rooms |
| `tools/play_robot.py` | v0: plays a recording through the live link, to try `mac/live.py` without the robot |
| `robot/lidar.py`, `orbbec_camera.py`, `detector.py` | Lidar, colour + depth camera, optional YOLO person finder |
| `mac/people_finder.*`, `vlm.py` | Finding people (Apple Vision), telling them apart (Qwen) |
| `mac/tracker.py` | Holding on to one person among several |
| `tools/safety_faults.py`, `safety_drive.py`, `safety_sim.py` | v0: break the safety program on purpose, first real drive, simulated rooms |
| `mac/lidar_align.py` | Which way the lidar points, compared with the depth camera |
| `mac/replay.py`, `evaluate.py` | Trying the tracker on recordings |
| `tools/record.py`, `lidar_calibrate.py`, `stop_test.py` | Run on the robot through `pi.sh`: record, calibrate, measure stopping distance |
| `tools/*_bench.*` | Speed and accuracy of Qwen and Apple Vision on this Mac |
| `architecture/` | The v0 design. Edit the YAML, raise `version`, then run `tools/draw_architecture.py` |
| `tools/drive_report.py`, `turn_test.py` | Where a recorded drive lost time, and how well the robot turns |
| `tools/recorder_check.py` | Checks the recorder on the Mac with a crash, a full disk and a slow disk |
| `tools/drive_check.py` | Checks on the Mac every way that driving by hand must stop, and the view from above. `practice`: try the page in a pretend room |
| `tools/xbox_check.py` | The same for the Xbox controller, with a stand-in one |
| `tools/go_check.py` | Checks the rules before and during GO on the Mac: battery, link, drops, backing up |
| `tools/silent_test.py` | Do the wheels stop by themselves when the robot's computer dies? Needs the wheels off the ground (S2) |
| `tools/ghost_check.py`, `drop_check.py` | Reproduce bugs F1 and S1 on the Mac |
| `LEARNINGS.md` | What to know before changing anything |
| `BUGS.md` | What is wrong or missing, how bad, and when it counts as fixed |
| `NOTES.md` | The story so far, hardware notes, camera stool design |
