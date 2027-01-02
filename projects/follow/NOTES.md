# Conversation summary: follow bot and camera stool

What to know before changing anything: [LEARNINGS.md](LEARNINGS.md). What is wrong: [BUGS.md](BUGS.md). This is the story.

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
  going down (S1 in BUGS.md). The robot's outline is about 20 x 20 cm by the ruler (2027-01-01); 30 x 28 was a guess.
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
1. Turning is too weak because the **wheels slip** (`pi.sh turn-test`, 2027-01-01, smooth wood floor, 12.1 V).
   All four wheels reach the speed they're told, but told 1.2 rad/s the robot turns 0.2-0.3, told 2.0 it turns
   0.3-0.4. It grips up to about 0.4 rad/s, then lets go and turns slower the faster the wheels spin. Cause:
   the **two back wheels (motor board end) are on each other's side**, seen in a photo from above: both left wheels
   have rollers like / and both right ones like \ (camera end at the bottom). All four must form an X. As it was, the
   back wheels push sideways instead of turning it. **Swapped and solved, 2027-01-01:** it now turns as fast as told, up
   to 2 rad/s.
   The board is also slow to react: `push()` in `robot/obstacles.py` asks for more until the gyro agrees.
2. Hold on to legs by position and movement (lidar, depth) when the finder sees nobody.
3. When someone crosses close by: turn towards them while backing away or sidestepping.

After that drive, not driven for real yet:

- **Why legs got lost:** close up, the box finder draws a second box around one leg. That became "someone
  else" and took over. Now a leg-sized box inside a bigger one is dropped (`_legs` in `mac/tracker.py`), and
  pieces of the person outline count as legs ("part"): they say where someone is, never who.
  Saved losses replayed, pictures held of those with someone in them: 23 -> 61 of 65, 14 -> 14 of 28
  (they really went behind a paper bag), 4 -> 22 of 55. Distances there are guessed, no depth was saved.
  `rec-130221` is unchanged: 72% right, 0 wrong.
- **The catch:** a whole person cut off by the edge of the picture looks as narrow as a leg. Dropping those let the
  track pass to someone else (1.6% of the time against 0.3% in 60 simulated rooms with two people). So at the
  edge it only happens within 0.8 m, with nobody else seen for a minute.
- **Walking past close by:** nearer than 1.1 m and off to the side, it turns after them while backing away at
  0.15 m/s. Quick turn (up to 2 rad/s) when nobody else was seen for a minute, else 1.2: quick turns
  mix people up. Simulated (`cross`), one person: in view 71 -> 80%, back after 0.4 s instead of 0.8 s.
  Nothing low beside or behind it can be seen, and it needs the weak turning solved first.
- Mix-ups hang on a few bad rooms: compare at least 60 rooms with two people before believing a change.
- **Losses now also save depth and lidar**, so they can be replayed properly.
- **Toddler** (`follow_sim.py 60 0.3 1.2 toddler`: 85 cm, sudden turns and sitting down, walks at the robot):
  sure of them only 35-47% of the time. Touched them at 0.12 m/s at most at 1.2 m, 0.18 at 0.8 m; they
  walked into the robot about 5 times a minute. Whether the finder sees a real toddler is not tested.
- **Wheels-locked test from a counter top** (313 s, three people, mostly upper bodies): sure 76% of the time,
  searching 13%. Three of the 5 losses were the target leaving the picture; it was sure again 11-21 s later (no pictures show whether rightly). One came right after a click, one when
  somebody walked in front.
- **It followed the wrong person for 7.7 s, sure of them.** The target walked out past the left edge, in front of
  someone standing there. So gradually that the looks of the last half second were already the other person's,
  and looking like that half second cleared the alarm. Now it remembers for 20 s where others stood
  (`stood` in `mac/tracker.py`); there only the VLM can clear it. Rebuilt from real pictures: wrong in 3 of 8
  tries before, 0 of 8 after. `rec-130221` and simulated rooms unchanged. Not tried live yet.
- Only losses were saved, so that switch left no pictures. Clicking on someone while it follows now saves the
  15 s before (`pi_reports/lost/*-click`).
- **Second counter-top test** (516 s): after a click and the person leaving, it was never sure of them again, though
  the orange box was mostly on the right person. Causes: looks were only compared legs-with-legs or body-with-body,
  so someone learned close up said nothing about someone further off; a click threw away what was known; and Qwen
  saw a mix of other people as "person 2".
- **Recognition rebuilt** (`mac/tracker.py`):
  - The picture at the moment of choosing is pinned for good, and always one of the two Qwen sees of the target.
  - A clear likeness to the trusted looks for 8 pictures makes it sure; a fair one is for Qwen to decide. Qwen sees
    the two other-people pictures most like the person in doubt.
  - While sure, looks nearer to someone else are held back and Qwen is asked. Before, the track could slide onto
    somebody and then LEARN them as the target: one simulated room was wrong 37% of the time.
  - The orange box needs some likeness, so it stays off people who look nothing like the target.
- Results, before -> after: that person coming back (4 clips of 1231-18*, real pictures, Qwen live) sure 0% -> 56%, never
  wrong; `rec-130221` 72% -> 79%, never wrong; 140 simulated two-person rooms, wrong 1.0% -> 0.1%, worst room 37% -> 1.7%.
  The clips were also used for tuning. Live: see the third test.
- **Third counter-top test** (231 s, three people, wheels locked): sure 78% of the time. Recovered the clicked person
  after people crossed in front and after they left. **Once green on the wrong person, 2.3 s** (130-132 s): they stood in
  front of the target, and were only LESS unlike it than the other person in view.
- Fixed since, not tried live: someone must look like the target in their own right, not just more than the others; Qwen
  alone decides only above 1.3 (live: right person 1.1 to 2.1, others up to 1.1). Replay of the saved moments: never green
  on the wrong person. `rec-130221` 87%, 97% facing, 92% legs only, never wrong. 140 rooms: still 0.1% wrong.
- **Qwen took 1 s a question live**, not 0.3: its comparison pictures changed nearly every time, and new ones have to be
  read first. Now they change only for a clearly better match (`SWAP`): over half the questions take 0.3 s.
- The orange box still lands on people standing in front of the target: it would turn towards them, not drive.
- Crossing with only legs in view swings on a few looks: A from 21 s in `rec-130221` went 24 -> 52 of 56 with this change.
- **Wi-Fi** lost 10-12% of packets in two of three tests that evening, power saving off. It then stands still or
  reacts late. `follow-check` fails at random because of it; run on the robot itself it passes.

**First walk at an easy pace, 2027-01-01** (101 s of GO, sure 33 s; `pi_reports/drives`, `tools/drive_report.py`):

- **Tight corner:** it drove straight at where the person was last seen, and stood against the fridge for 8.5 s.
- **Wide corner:** the tracker's own fault. Facing backwards, the person's direction was off by a full turn, so it no
  longer believed it was them. Fixed (`wrap` in `mac/tracker.py`). `rec-130221` played as if the robot faced
  backwards: old 45% right and 4 pictures wrong, new 87% and none, the same as facing forwards.

**The planner** (`robot/planner.py`, used by `robot/follow.py`), built after that walk:

- A map of the room from lidar and depth, 8 cm cells, and a route round whatever is in the way.
- Out of sight, it guesses where they can have walked (300 guesses, never through walls), rules out what the camera
  sees empty, and goes to the best place left, for 25 s at most.
- Told to turn and nothing happens for 1 s: it tries the other way round.
- Simulated person walking round a block (`follow_sim.py ... corner`, 0.7 m/s, 48 rooms, half of them not used for
  tuning): sure 33-36% of the time instead of 13%, found again after 6 s instead of 53 s, no bumps. The person waits
  when it has lost them for 4 s. With a second person about, wrong 3.9% of the time.
- "In view" for corner rooms was too high in results before this was fixed on 2027-01-01: it ignored the block in between.

**It can't drive sideways.** Told 0.2 m/s sideways on this floor, the wheels report 15 cm and the robot moves 1-2 cm by
the lidar, and swings round 35-45 deg unless the gyro holds it. So `SIDE_TOP = 0` in `robot/follow.py`. Worth checking:
wheel rollers, dust, the floor. `tools/pi.sh turn-test slide` measures it again.

**Second walk, 2027-01-01** (327 s of GO, sure 129 s, 29 m; battery 10.3 V; the first drive of the planner):

- Long straight stretches went well, up to 3 m behind the person.
- Two waits of about 20 s for the person's old footsteps, 55 s of turning to and fro on one spot, and long searches.
  Each is a bug of its own now: F1 to F5 in BUGS.md.
- "Was it its own doing?" is a new part of `tools/drive_report.py`: 25 of 56 times it had just turned away from them.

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
