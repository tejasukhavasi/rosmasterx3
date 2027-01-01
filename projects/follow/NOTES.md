# Conversation summary: follow bot and camera stool

Paths are relative to `projects/follow/`. Covers work done with Claude on 2026-11-26 (follow bot, robot repair) and
2026-12-23 (camera and stool design). Written 2026-12-31.

## Where things stand

- **Follow bot:** works on the robot. You tap something in the video, check the
  green highlight, press GO, and it follows. It still loses or re-picks the
  target too often (see "Known problems").
- **Depth camera:** working through Orbbec's v1 SDK, built on the Pi.
- **Lidar:** working and calibrated. Its USB connection has dropped out before (see
  "Hardware findings"); moved to another port on 2026-12-31.
- **SD card:** repaired after filesystem corruption, but still suspect.
- **Camera stool:** design proposed, nothing modelled or printed. Waiting on
  measurements and a USB power check.

## Follow bot

Run from the Mac with `./tools/pi.sh run`, then open
`http://yahboom.local:6501`. Ctrl+C stops the robot and copies the log and debug
pictures into `pi_reports/run-<time>/`. Run `./tools/pi.sh` alone to list every
command. Do not use `sudo`: OpenCV is installed for the `pi` user only.

| File | Purpose |
|---|---|
| `robot/follow_bot.py` | Vision, control loop and web page |
| `robot/orbbec_camera.py` | Colour and aligned depth through Orbbec's SDK |
| `robot/lidar.py` | RPLIDAR A1 reader, free distance ahead and behind |
| `robot/detector.py` | Optional YOLO person finder (`--finder`), off by default |
| `pi.sh` | Deploy, run, record, calibrate (`tools/pi.sh` at the top of the repo: diagnose, back up, repair) |

How it behaves:

- **Selecting:** a tap picks out the object by distance if the depth camera sees
  it, otherwise by its patch of colour (needed for the small pink ball).
- **Following:** keeps 1.2 m away, +/-0.15 m. 0.8 m was tried and reverted.
- **Identity:** remembers the target's colours and width, and after a loss only
  accepts something that matches.
- **Searching:** spins the way the target was heading, about one turn in 4 s,
  and gives up after 30 s. Backs up first if the target was too close.
- **Lidar guard:** slows from 0.8 m, stops at 0.4 m, and will not reverse into
  things. **No lidar, no driving:** the robot stands still and says so if the lidar is
  missing at the start, unplugged (stops within 0.1 s) or silent (0.6 s). After a dropout,
  restart the follow bot. `--no-lidar` drives on the camera alone.

### Known problems

- In the last logged runs it repeatedly let go of the target and picked it up
  again. Several re-picks were weak matches (0.46-0.47) that were dropped soon
  after, so the looser "nearby" rule (`NEARBY_SIM`) is the first thing to look at.
- Colour matching cannot separate people dressed alike, and depth cannot separate
  things that touch at the same distance.
- The depth camera cannot measure closer than about 0.6 m, and gets no reading
  from the small ball or the glossy floor.
- Matching thresholds were tuned on one recording of one person.
- Left/right in the lidar view is right: checked against the depth camera (2026-12-31).
- The lidar guard can miss someone stepping quickly into the robot's path: a full lidar
  view takes 0.2 s, and it doesn't use the depth camera.

## v0 so far

Step 1 of 3, safety on the robot, is built and passed its first real drive (2026-12-31): told to
drive at a wall at 0.3 m/s, it stopped by itself 0.41 m away, measured from the lidar.
That drive also showed that the gyro counts right turns as positive (fixed in `safety.py` and
`mac/replay.py`), and that the robot drifts about 7 degrees to the right over 2.4 m.

- `robot/obstacles.py`: the obstacle map and the speed limits. `robot/safety.py`: the only
  program that drives, plus a watchdog process. `robot/hub.py`: camera depth to obstacles.
- Checks: `tools/pi.sh safety-check` (15 faults on stand-in motors), `safety-look` (real
  sensors, no driving), `safety-drive` (drives at a wall), and `tools/safety_sim.py` on the Mac.
- Simulated, 80 rooms it wasn't tuned on, 990 m of reckless driving: 2 bumps into things
  standing still, both low toys at 0.25 m/s or less (old guard: 195). 12 with people walking,
  mostly striding in from the side.
- Known gaps: low things (under about 12 cm) beside or behind it, no detection of stairs
  going down, and the robot's outline (30 x 28 cm) is an estimate to be measured.
- Depth camera, worked out from recordings: 10 cm high, tilted up 5.7 degrees, 3 cm ahead of the
  lidar. The wooden floor gives no depth reading at all.

Step 2 of 3, the live link, is built and ran on the robot with the wheels locked (2026-12-31).
Nobody was in view then, so live tracking has only been tried on `rec-130221`, played through
the real link with `tools/play_robot.py`.

- `tools/pi.sh live ["who"]`, then http://127.0.0.1:6530. `robot/link.py` is the robot's end,
  `mac/live.py` the Mac's. Pictures travel inside SSH; neither end is open to the Wi-Fi.
- 15-16 sets a second at 0.9 MB/s. Picture taken to target known on the robot: typically 60-90 ms,
  with spikes of 300-600 ms. Sending the camera's own JPEGs (83 kB) took about 85 ms, so they are
  re-packed at quality 65 (31 kB); that costs the person finder no more than quality 80 does.
- The spikes may come from the Pi's Wi-Fi power saving, which is on. Not tried without it.
- The target is kept in room coordinates from the moment the picture was taken: at 1 rad/s and
  0.15 s of delay that removes 8 degrees of error. Older than 0.8 s counts as no target.
- Load on the Pi: about half of one core out of four. The safety program kept its 40 a second.
- Choosing by words: on its own the wrong person can score up to 1.0 (mean of 3 looks) and the
  right one is often lower, so below that the page asks you to click. Tuned on this one recording.
- Someone chosen while alone in view can't be told from a stranger after being lost (similarity
  about 0.6 for both), so they are chosen again by the same strict rule, or by a click.
- Played through the link: right person followed in 49-60% (pink) and 69-82% (blue) of the pictures
  where they were in view, never the wrong one. In between it waits, or asks.

Step 3 of 3, following, drove for real for the first time on 2026-12-31, at up to 0.3 m/s. It followed
slow movement well and lost the person as soon as they walked at a normal pace. They once passed about 0.2-0.5 m from it; whether anything touched is not recorded.

- **The loss while driving:** they walked from 2.3 to 3.3 m away in 3 s, and detection stopped with them
  7 degrees off the middle, so they had not left the picture. Why is not known: no pictures were kept.
  Now the pictures around every loss (2 s before to 3 s after) go to `pi_reports/lost/`, newest 30.
- **Changed after it, not driven for real yet:** it matches their walking speed (up to the top speed),
  drives to where it last saw them for up to 4 s, then turns the way they were walking. If something
  blocks the turn it looks the other way round. Starts at 0.5 m/s, was 0.3; the most is 0.7.
- A normal walk is 1.1-1.4 m/s, so it still falls behind and has to catch up when they stop.
- **The simulation does not show this loss:** walking off at 1.1-1.4 m/s it keeps them in view 96-99% of
  the time even with the old code (`follow_sim.py 60 0.7 1.2 walk plain`). Don't trust it on this.
- **Wi-Fi** stalled for about 4 s during the search, with over 1 s of delay.

- `tools/pi.sh follow ["who"]`: the same page as `live`, and GO makes the robot move. `robot/follow.py`
  turns the target into a wish, 30 times a second; `safety.py` still decides. Starts at 0.5 m/s, 1.2 m.
- It drives when sure who it is, and only turns when unsure. Lost: see above.
- GO goes off when: Stop, space or Escape is pressed, the page is hidden or closed, somebody else is
  chosen, or the robot or Mac goes quiet for 2.5 s. It never comes back on by itself. Targets older
  than 0.8 s already make it stand still.
- `tools/pi.sh follow-check` (wheels locked, invented target): Stop reached the robot and showed in 0.3 s.
- Simulated (`tools/follow_sim.py`, 100 rooms, 0.3 m/s): one person in view 81% of the time, back 1.2 s
  after a loss (median); touches only low toys, at 0.25 m/s or less.
- **Hand-overs:** with two people the track could pass silently from the target to the other person when
  the camera turns: 8% of the time in simulation. `HANDOVER` in `mac/tracker.py` brings that to about
  1%; in `rec-130221` still 0, with 72% right (was 75%). The simulated people are as alike as the
  two in that recording; people dressed alike will be harder.
- "whoever", "anyone", "the first person" follow whoever is nearest. Someone alone, back within 3 s with
  nobody else ever seen, is taken to be the same person.
- **Wi-Fi:** the robot is on 2.4 GHz with power saving on, and at times drops to 5 pictures a second,
  0.3-0.6 s late. That is why targets up to 0.8 s old are used; in simulation it then still follows.

Second real drive, 2026-12-31 evening (4 losses saved, 3 of them while following):

- **The finder misses legs close up.** In all 3 the person was 0.7-1.3 m away, only legs in view, mostly
  blurred, and plainly in the picture while the finder saw nobody.
- **The robot hardly turned.** Told 0.6-1.2 rad/s (34-69 deg/s) it turned about 3-10 deg/s; the pictures
  agree with the gyro. In the first drive the same 0.6 rad/s gave 30 deg/s. Driving straight worked. Cause
  not known yet: check the wheels one by one. Battery 11.2 V, Pi not short of power.
- **Grey, cut-off pictures on the page:** the page's own fault, not the camera's (0 of 601 cut off at the
  camera). Pictures were separated by `--f`, and those 3 bytes turn up inside a picture about once every
  20 s: the browser cut it there and the video stopped for good. Now a long marker (`MARK` in
  `mac/live.py`). The tracker was never affected. `orbbec_camera.py` also skips damaged pictures now.
- **After a loss it rarely recovered:** of 288 s, 41 s holding the person, 172 s searching, 47 s waiting for
  a click. All losses while following were at 0.7-1.3 m; further away it held on for 20 s.

Next, in this order:
1. Check the wheels one by one: turning is too weak.
2. Hold on to legs by position and movement (lidar, depth) when the finder sees nobody.
3. When someone crosses close by: turn towards them while backing away or sidestepping.

## Hardware findings

- **Lidar:** RPLIDAR A1, 115200 baud. It needs its own USB cable to the Pi; the
  motor board does not pass its data on. Forward is lidar angle 0 degrees
  (the 349 used at first came from a mistake in the calibration tool, since fixed).
- **Driving (measured 2026-12-31, `tools/stop_test.py`, two runs at each speed):**

  | Told | Really went | Rolled after the stop | Standing still after |
  |---|---|---|---|
  | 0.15 m/s | 0.15 | 1 cm | 0.15 s |
  | 0.30 m/s | 0.29 | 2 cm | 0.20 s |
  | 0.50 m/s | 0.49 | 5 cm | 0.25 s |
  | 0.70 m/s | 0.68 | 9-10 cm | 0.30 s |

  The board's own speed reports agree within about 0.03 m/s. Add up to 0.2 s for the lidar to
  notice something: about 25 cm in all from 0.7 m/s for something standing still. It starts
  slowly (80% of its speed after 0.6-1.0 s), which is why a 12 cm calibration drive covers 7 cm.
- **The lidar's USB connection drops out:** missing on 2026-11-27 and again on 2026-12-31, the
  second time while driving (`usb 3-1: USB disconnect`), with no power fault logged. Suspect the cable.
  It held on a new port through two 0.7 m/s runs. Closing it there takes 5 s and logs `0x12 status: -110`; harmless so far.
- **Lidar speed varies:** 4.7 turns a second in some sessions, 7.1 in others.
- **Depth camera:** Orbbec Astra Pro Plus. Only the SDK's v1 (`main`) branch
  supports it. Once the SDK has used it, `/dev/video0` disappears until a re-plug
  or reboot, so colour must also come through the SDK.
- **USB:** the DragonRise device is the gamepad receiver, not Wi-Fi. The follow
  bot does not use it, so that port can be freed.
- **Wi-Fi:** the Pi is set to prefer the home network over its own ROSMASTER
  hotspot. Whether that survives a reboot has not been confirmed.
- **SD card:** a forced disk check fixed it, leaving 68 fragments in
  `/lost+found`. The log also showed card communication errors. Plan on a new
  card, and shut down with `sudo shutdown now`. Robot files were backed up to
  `pi_backup/` on the Mac (not in git).

## Camera stool design (proposed)

**Goal:** see the surroundings and read facial expressions of people 5-7 ft tall.

**Lens height: about 0.55 m above the floor**, on a stool roughly 400 mm tall.
Expressions become unreliable beyond about 30 degrees of upward angle. At 0.55 m
that limit is met at 1.5 m from a 5 ft person, 2.0 m for 6 ft and 2.5 m for 7 ft.
Distance helps more than height, so the robot should back off to 2-2.5 m to read
faces. A taller stool would wobble at the wheels' shaking frequency and tip more
easily.

**Two cameras:**

1. Faces: Pi Camera Module 3 Wide, mounted in portrait and tilted up about 15
   degrees. Uses the Pi's camera connector, not USB. Needs a Pi 5 ribbon cable of
   about 500 mm, and changes to the camera lines in `config.txt`.
2. Awareness: a 4K, 180 degree USB fisheye facing forward, run at 5-10 frames a
   second. Check that 180 degrees is the horizontal angle, not the diagonal.

**Stool:** two storeys of about 200 mm (fits the Bambu P2S), four splayed hollow
legs about 18 mm square, a brace ring halfway, PETG or PETG-CF, legs printed lying
flat. Bolt through the green top plate, not the brass posts that hold the
electronics board. The legs will block part of the lidar's rear view, and the
software must ignore those angles or the robot will refuse to reverse.

The stiffness and tipping figures behind this are estimates that assume a 3 kg
robot, 80 mm wheels and typical PETG.

**USB power:** the Pi 5 gives its USB ports 1.6 A in total with a recognised 5 A
supply, otherwise 600 mA. The estimated load with the fisheye is 1.0-1.3 A. The
backed-up `config.txt` does not force the higher limit, and which one applies is
not yet known. If it is 600 mA, use a powered hub.

## Next steps

1. Secure the lidar's USB cable and check that it stays connected while driving.
2. Run the USB power check, with the lidar plugged in and the follow bot running:

   ```bash
   ssh -t pi@yahboom.local 'vcgencmd get_config usb_max_current_enable; vcgencmd bootloader_config | grep PSU; vcgencmd get_throttled; vcgencmd pmic_read_adc EXT5V_V; sudo dmesg | grep -iE "over-?current|voltage"; ls -l /dev/rplidar' | tee pi_reports/power.txt
   ```

3. Measure for the stool: height of the top plate above the floor, its length and
   width, free hole positions and diameters, and height of the lidar's top above
   the plate. Also check access to the Pi's camera connectors, and decide whether
   drilling the plate is acceptable.
4. Agree the lens height and two-camera split, then model the stool.
5. Tune target matching using the saved runs.
6. Replace the SD card.
