# TODO

Everything we want and everything that is wrong, in one list. Updated 2027-01-01.

> **Under way: FR8 and FR9** (the user agreed to the sequence on 2027-01-01). Phases 1 to 3 are built. The user
> drove it from the MacBook for 3.5 minutes on 2027-01-01, at a real staircase too, and found that obstacle and stair stops worked
> well. Phase 4, the Xbox controller, is written and tested with a stand-in; the real one is not paired yet, and collecting data comes
> later (user, 2027-01-01). Open in phase 0: S1 (one staircase, slowly, is not proof), S2 and the SD card. `drive` really moves the robot after GO.

- New wish: add it to the features, with the next FR number. New bug: one line in the table here, the details in the
  project's `BUGS.md`. Numbers are never used again.
- **No driving until S1 and S2 are dealt with**, except with stairs physically blocked off and someone beside the robot.

## Feature requests

| Nr | What | Needs first | State |
|---|---|---|---|
| [FR8](#fr8-drive-from-the-macbook-seeing-what-the-robot-sees) | Drive from the MacBook with the keys, seeing what the robot sees. Gives dataset A | S1, S2, S3, I1, I2 | built, first real drive done |
| [FR9](#fr9-drive-with-the-xbox-controller-walking-beside-it) | Drive with the Xbox controller, walking beside it, no screen. Gives dataset B | S1, S2, S3, I1, I2 | written, real controller not tried yet |
| [FR3](#fr3-teach-a-world-action-model-from-both-datasets) | Teach a JEPA-style world action model from both datasets, with LoRA | FR8, FR9 | requested, future |
| FR4 | Follow our toddler | S1 to S5, R1, R2, R4 | requested, future |
| FR5 | Camera stool, to see surroundings and faces. Design in [NOTES.md](projects/follow/NOTES.md#camera-stool-design-proposed) | measurements, USB power check | designed |

"Follow <anything>", not only people, is filed as [R3](projects/follow/BUGS.md#r3).
FR1, FR2, FR6 and FR7 became FR8 and FR9 on 2027-01-01.

### Driving by hand, two ways

FR8 and FR9 are separate features that share their foundation. They end with two checked datasets. Training a model on those is
a request of its own, FR3.

| | FR8: MacBook, dataset A | FR9: Xbox, dataset B |
|---|---|---|
| The driver sees | only what the robot senses | the real room, no screen |
| So the choices | can be explained from the robot's own data | also use things the robot can't know, such as who is round the corner |
| Controls | keys: on or off, so in steps | sticks: smooth, any speed |
| Delay | picture usually 70-170 ms old, with spikes to 2 s, plus the way back for the keys | next to none |
| In the picture | no driver | often the driver's legs |
| Best for teaching | **what to do**: how to choose from what it senses | **what happens**: how the world changes when it moves, smoothly and in many places |
| If the link drops | stops | keeps driving and recording: no Wi-Fi needed |

"Best for teaching" is what I expect, to be tested in FR3. The two are never mixed without a label.

**Shared by both:**
- Every order goes through the safety program. It can hold the driver back, and nothing gets round it.
- It moves only while something is held down, and stands still within 0.5 s when the keys, controller or link go quiet.
- One recorder, running on the robot, one format. It can't be added to afterwards, so from the first session it holds:
  - what the driver asked for, what the safety program let through, and what the robot really did, each with its time;
  - the camera's own pictures, full depth, lidar, gyro, wheel speeds and battery, on one clock;
  - which dataset (A or B), the task in words, which driver, how it went, and the version of robot and software.
- Mistakes and near misses are kept, and marked.
- The same limits for the driver as for the robot: 0.7 m/s, and not sideways until F7 is solved.
- It lives in `projects/teleop/`. Being the second project to need the safety program, sensors and link, it is the moment to move
  those out of `projects/follow/` into a shared folder.
- Recordings show the family. They stay on this Mac and the robot unless the user decides otherwise.

### FR8: Drive from the MacBook, seeing what the robot sees

**Asked for:** a nice teleoperation interface that shows what the robot sees, driven with the MacBook's keys, as training data.

- **The view:** the camera picture, and beside it the room from above: what lidar and depth see now, what is only remembered, and
  where the robot can't see. Also what was asked for, what the safety program held back and why, speed, battery and link.
- **The keys** (proposal): W and S drive, A and D turn, Shift for faster, space stops. A key let go, a hidden page or another window in
  front stops it too.
- **No help the robot doesn't have:** the driver should look at the screen, not at the robot. Otherwise A turns into a slow B.
- Keys are steps. They need a gentle run-up, and the recording keeps both the key and the speed it became.
- The recording also keeps which picture was on the screen at each moment, so that the delay can be taken out later.
- **Built 2027-01-01:** `tools/pi.sh drive`, or `drive-locked` with the wheels locked; page at http://127.0.0.1:6531. Parts:
  `robot/hand.py`, `mac/drive.py`, `mac/drive.html`. Speeds to try out: 0.25 m/s (Shift 0.5), turning 46°/s (Shift 86°/s), back 0.12 m/s.
- It slows down when the driver's view is over 0.35 s old and stands still at 0.8 s. Typical over Wi-Fi: 0.16 s, 95% within 0.25 s.
- "No room to turn" doesn't refuse GO here, unlike when following, so that a driver can get out of a corner. Each turn is still checked.
- **First real drive, 2027-01-01** (`pi_reports/recordings/20270102-125317`): 215 s, 20 m, up to 0.5 m/s, 12.1 V. Held back for 27 of
  the 128 s it was asked to move: 7 s at the stairs, 7 s by something low that was last seen 20 to 29 s before (F1), the rest by legs, a door frame, and
  floor behind it that it didn't know. The driver's view was 0.16 s old, 95% within 0.55 s; 13% of the key messages came late enough to slow it down.
  No task was typed in, so the recording has no label saying what was being done.
- Checks: `tools/drive_check.py` (every way to stop, and the view against a pretend room). Add `practice` to drive in the pretend room.

**Done when:** someone who sees only the screen drives from one room to the next and back without touching anything, 5 times out of 5,
and can say from the screen why the robot slowed down each time.

### FR9: Drive with the Xbox controller, walking beside it

**Asked for:** a second way to drive, with the Xbox controller, near the robot and without a screen, as a distinct second dataset.

- **The controller talks straight to the robot** over Bluetooth, so no Mac and no Wi-Fi are needed while driving. Pairing with the Pi has
  to be tried first. The robot already has gamepad software (`joystick`, `python3-pygame`).
- **The sticks** (proposal): left one drives, right one turns, and a trigger has to be held for it to move.
- **Without a screen it has to speak in other ways:** the controller shakes when the safety program holds it back, and the robot beeps when
  recording starts and stops or the battery is low. Whether shaking works from the Pi has to be tried.
- **Buttons** to start and stop recording, and to mark "that was good" or "that went wrong". The task is chosen before setting off.
- **Walk behind the robot** where possible. Otherwise the model may learn to head for the driver's legs.
- It records on the robot, for a whole session: not on the failing SD card (I1). A USB drive is the likely place.

- **Written 2027-01-01** (`robot/xbox.py`, `tools/pi.sh xbox`, or `xbox-locked` with the wheels locked). Never yet with the real controller or on the robot.
  - Left stick drives, right stick turns, either trigger has to be held. Menu starts and stops, B stops. A marks "good", X "went wrong".
    The cross picks the next task from those given on the command line, and the robot beeps its number.
  - To try out: up to 0.5 m/s, 86°/s, back 0.12 m/s. Gentle near the middle of the stick.
  - It shakes hard when nothing is let through and softly when slowed down. Beeps: one at Menu, two short at the end, long ones for trouble
    (one: refused, two: not recording, three: battery under 10.8 V), four quick ones when the controller is gone.
  - It runs on the robot by itself. Ctrl+C on the Mac ends it, but losing the Wi-Fi or closing the window doesn't.
  - Yahboom's own joystick receiver is on the robot too; only a Microsoft controller counts.
- **Checks:** `tools/xbox_check.py`: 25 of 25 with a stand-in controller and robot. Still after letting go within 0.06 s, controller switched off at once,
  fallen silent 0.35 s. Recorded and played back the same.
- **To do with the robot on:** `tools/pi.sh xbox-pair` (the user holds the pair button), then `xbox-locked`. To find out: does shaking work, and
  **how long is the real controller silent while a stick is held still?** `SILENT_S` (0.4 s) rests on that. Linux notices an empty battery or a controller out
  of reach only after seconds, so the silence is what stops it. Pull the batteries while driving with the wheels locked.

**Done when:** ten minutes through the house without touching anything, recorded whole, and the wheels stop within 0.5 s when the controller
is switched off.

### Phases for FR8 and FR9

| Phase | What | Ready when |
|---|---|---|
| 0. Safe and sound | S1, S2, S3, S7, a new SD card (I1). Ask FR3 what its candidate models need recorded | bugs closed, and a list of what must be recorded |
| 1. The recorder | Shared by both, on the robot, with playback (also closes I2). **Built 2027-01-01** | a session plays back with every sensor and order within 50 ms of each other |
| 2. MacBook, simple | FR8 with today's picture and the keys. **Built 2027-01-01** | stops in every test: key up, page hidden, link cut. Passed with a stand-in robot, and with the real one's wheels locked. First real drive 2027-01-01 |
| 3. MacBook, complete | the view from above, and what safety holds back. **Built 2027-01-01** | "done when" of FR8: first real drive 2027-01-01, room to room from the screen not counted yet |
| 4. Xbox | FR9: pairing, sticks, shaking and beeps, marks. **Written 2027-01-01**, pairing and the wheels-locked try are still to do | "done when" of FR9 |
| 5. Two small datasets | The same ten situations both ways, a few times each. Play them through today's planner and list where it would have chosen differently | the differences are filed as bugs, and the data is checked before recording more |

- **MacBook before Xbox**, because the page, link and stop already exist. The Xbox needs the recorder to work without a Mac.
- **Phase 5 pays off without any model:** the driver's choices are the yardstick for how the robot should do its task, such as how close
  it keeps, how wide it takes corners and when it waits.
- **Ten situations**, for example: both kitchen corners, following someone to another room, them leaving, people crossing, waiting, a narrow
  gap, finding someone. If following is the task, somebody else has to be followed while you drive.
- Two of the ten are set aside from the start, for FR3 to test with.

### FR3: Teach a world action model from both datasets

**Asked for:** in the future, LoRA fine-tune a strong JEPA-style embedded world action model on both datasets (FR8, FR9).

The idea: such a model learns to predict what the robot will sense next if it does this or that, and picks actions by
comparing those futures. LoRA trains a small add-on and leaves the big model as it is, so it needs far less data and memory.

To know before building:
- **Which model.** Looked up 2027-01-01, none of them tried:
  - [V-JEPA 2-AC](https://github.com/facebookresearch/vjepa2) is the closest to what was asked for. Code mostly MIT; the licence of the weights still
    has to be checked. Trained on 62 hours of a robot arm. Large: 1 billion + 300 million numbers, and about 16 s of planning per action on a
    strong graphics card. Smaller V-JEPA 2.1 picture models exist (from 80 million), but without the part that knows actions.
  - [La-JEPA](https://arxiv.org/html/2611.08156) fine-tunes a V-JEPA 2.1 with LoRA on 100 demonstrations per task. Code is public. Made for robot arms.
  - [Navigation World Models](https://github.com/facebookresearch/nwm) is about driving around by camera, the nearest to our task, with public weights, but it
    is not a JEPA, and not for commercial use. [InJePA](https://arxiv.org/pdf/2610.23896), a JEPA for finding the way, couldn't be read yet.
- Most such models take colour video only. Lidar and depth would need an addition of their own, or only help with checking.
- **Where it is trained.** This Mac (M2, 24 GB) may be too small. Renting a machine means uploading recordings of our home:
  the user decides, not decided yet.
- Where it runs and how fast. The Pi won't carry a large model, so on the Mac, over the Wi-Fi.
- What it is for first: following, going somewhere, or finding its way. That decides what to record.
- How to use two unlike datasets: one model told which is which, or first B for how the world moves and then A for what to do. Try A alone,
  B alone and both, to see what each one adds.
- **What these models need recorded** (V-JEPA 2-AC, from its paper and code): pictures at 4-5 a second, 256 pixels square, in runs of 16; where the robot
  was at each picture; and the action as the change in position until the next one. So our recorder keeps every picture (10 a second or more), the
  position, and the orders, all on one clock. Anything slower or smaller can be made from that later, never the other way round.
- It only ever asks. The safety program keeps the last word.

**Done when:** on recordings it never saw, it predicts better than "nothing changes" and better than the untrained model. Only then
does it drive.

## Bugs

Severity: 1 can hurt someone or wreck the robot · 2 stops it from following · 3 makes it worse · 4 tidying up. Details,
evidence and "done when" are in [projects/follow/BUGS.md](projects/follow/BUGS.md).

| Nr | Sev. | What | Cause | State |
|---|---|---|---|---|
| [S1](projects/follow/BUGS.md#s1) | 1 | Nothing stops it at stairs going down | known | part built, sensors needed |
| [S2](projects/follow/BUGS.md#s2) | 1 | If the Pi dies while driving, the wheels may keep turning | likely | test written |
| [S3](projects/follow/BUGS.md#s3) | 1 | Drives on with a nearly empty battery | known | built, voltages to measure |
| [S4](projects/follow/BUGS.md#s4) | 1 | Blind to low things beside and behind it, and it backs up | known | open |
| [S5](projects/follow/BUGS.md#s5) | 1 | Someone stepping in front of it was never tried for real | open | open |
| [S6](projects/follow/BUGS.md#s6) | 2 | Goes looking anywhere in the house, with no limit | known | open |
| [S7](projects/follow/BUGS.md#s7) | 2 | GO works before anything has been checked | known | built, to see on the page |
| [S8](projects/follow/BUGS.md#s8) | 2 | Older programs drive without the safety program | known | open |
| [F1](projects/follow/BUGS.md#f1) | 2 | Stops for things that have gone, such as old footsteps | known | open |
| [F2](projects/follow/BUGS.md#f2) | 2 | Turns away from the person it can see, and loses them | known | open |
| [F3](projects/follow/BUGS.md#f3) | 2 | Stands blocked without trying another way | known | open |
| [F4](projects/follow/BUGS.md#f4) | 2 | After losing someone round a corner it mostly spins | likely | open |
| [F5](projects/follow/BUGS.md#f5) | 3 | Far slower than it is allowed to go | known | open |
| [F6](projects/follow/BUGS.md#f6) | 3 | Loses people who come close | likely | open |
| [F7](projects/follow/BUGS.md#f7) | 3 | Can't drive sideways | open | open |
| [R1](projects/follow/BUGS.md#r1) | 2 | Can take someone else for the target | known | open |
| [R2](projects/follow/BUGS.md#r2) | 3 | An adult and a child together are one box | likely | open |
| [R3](projects/follow/BUGS.md#r3) | 3 | Follows people only, not things | known | open |
| [R4](projects/follow/BUGS.md#r4) | 3 | Nobody knows if it recognises a toddler | open | open |
| [I1](projects/follow/BUGS.md#i1) | 2 | The SD card is failing | likely | open, worse: camera won't start from it |
| [I2](projects/follow/BUGS.md#i2) | 2 | Most of a drive isn't recorded, and old test clips get deleted | known | built, to see on a real drive |
| [I3](projects/follow/BUGS.md#i3) | 2 | The simulator misses what goes wrong for real | known | open |
| [I4](projects/follow/BUGS.md#i4) | 3 | A dropped connection ends the session without saying so | known | open |
| [I5](projects/follow/BUGS.md#i5) | 3 | Wi-Fi stalls for up to 2 s | open | open |
| [I6](projects/follow/BUGS.md#i6) | 3 | The lidar's USB connection drops out | likely | open |
| [I7](projects/follow/BUGS.md#i7) | 3 | A new backup overwrites the only good one | known | closed 2027-01-01 |
| [I8](projects/follow/BUGS.md#i8) | 4 | Notes and README are out of date in places | known | closed 2027-01-01 |

## Suggested order, once work starts again

Not agreed yet.

1. **Before it drives again:** S1 (gate now, sensors ordered), S2 (test with the wheels up), S3, S7. I1 and I7 alongside, because a dying card makes S2 worse.
2. **Record everything:** I2. Every later step is judged by it.
3. **The faults walk 2 showed:** F1, F3, F2, then F5. Small changes, all reproducible on the Mac.
4. **Walk 3**, stairs blocked off, no children. Compare with walk 2.
5. **Then corners:** I3, F4, F6, and S6 with them.
6. **Before anyone small is near it:** S4, S5, R1, R2, R4.
7. **When it matters:** F7, R3, I4, I5, I6.

**Where driving by hand fits:** its phase 0 is step 1, and its phase 1 is step 2. After that, FR8 can go before or beside the follow faults
of step 3. The user decides which matters more.
