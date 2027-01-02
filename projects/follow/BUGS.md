# Bugs and gaps: the details

Filed 2027-01-01, after the second walk. What we know in general is in [LEARNINGS.md](LEARNINGS.md).

- **Severity:** 1 can hurt someone or wreck the robot · 2 stops it from following · 3 makes it worse · 4 tidying up.
- **Cause:** *known* means reproduced or read in the code, *likely* fits the evidence, *open* means nobody has looked.
- Close a bug only when its "Done when" has been checked, and say here how. Numbers are never used again.
- "Walk 1" and "walk 2" are `pi_reports/drives/0101-115350.jsonl` and `0101-162129.jsonl`.

**No driving until S1 and S2 are dealt with**, except with stairs physically blocked off and someone beside the robot.

Which are open, and what comes first: [TODO.md](../../TODO.md). When a bug is closed, change it there and say here how it was checked.

## Safety

### S1
**Nothing stops it at stairs going down.**
- **Seen:** nothing has gone wrong yet. On the list of known gaps since 2026-12-31.
- **Cause:** the lidar looks flat, over the edge. The depth camera gets no reading from the wooden floor within 0.7 m, so floor and no floor look the same. `obstacles.py` only looks for things above the floor. Worse, following someone who walks down the stairs leads straight to the edge, and so do S6's searches.
- **What can work:** (a) a gate or boxes across the top, today. (b) Small distance sensors looking down, two in front and two behind: they measure the floor itself, work in the dark and at the back. This is the real fix. (c) The depth camera spotting the far side below floor level: always right on 29 saved clips (`tools/drop_check.py`), but that is one counter edge seen from one spot, never stairs. An extra, never the only protection.
- **Built 2027-01-01:** (c) is in `obstacles.py`: a drop seen in 3 pictures counts as a wall for 10 minutes, for the safety program and the planner. And the robot backs up only where its own wheels have been. Checked with `tools/go_check.py` on saved pictures (0 false alarms in 508 floor pictures, edge seen in all 579 from the counter) and on simulated stairs: it stops 22 cm before them at 0.3 m/s, but only 10 cm at 0.7, because the camera reads the lower floor late. **If nothing down there gives a reading, it sees no drop at all.**
- **Sensors to buy:** four VL53L4CD distance sensors (1 mm to 1.2 m, up to 100 times a second, 18 degrees wide, about 14 dollars each at [Pololu](https://www.pololu.com/product/3692)). All four start at the same address, so each needs its own switch-on wire. To be tried before fixing them in place: our shiny floor, which no source mentions, and the angle. Straight down they see the edge only when the nose is over it; slanted forward they see it sooner but the floor reflects less.
- **On the robot (2027-01-01):** no false alarm in the runs with the wheels held, each about a minute, standing in one spot, and a stand-in drop stopped it after 0.12 s.
- **At a real staircase (2027-01-01, driven by hand, someone standing on the stairs):** it knew of the edge about 2 s before it stopped. Driving at it aslant at 0.25 m/s, it stopped with the edge 19 cm ahead of its nose, and it refused every later try to go on. After driving along the edge and turning to face the stairs, the edge was 11 cm from its nose: turning is allowed that close. Distances are its own estimate, not measured with a ruler. For about 0.4 s in front of the edge the gate allowed 0.1 m/s, because the edge's place in its memory shifted by a few cm; the robot didn't move. The depth camera had no reading from the floor itself; it saw the legs and walls below floor level, as expected.
- **Not tried:** faster than 0.25 m/s, nobody on the stairs while driving up to them, backing up to them, in the dark, other stairs.
- **Done when:** held back by hand at a real staircase, it stops at least 20 cm from the edge in 20 of 20 tries: forwards, backing up, turning, in the dark, and with one sensor unplugged. Not one false stop in a whole walk.

### S2
**If the Pi dies while driving, the wheels may keep turning.**
- **Seen:** not yet. The card (I1) and the battery (S3) both make it more likely.
- **Cause:** the motor board repeats its last order for ever, as `safety.py` says at the top. The watchdog there guards against a crashed program, but it runs on the same Pi. Nothing guards against the Pi itself stopping.
- **First:** `tools/pi.sh silent-test wheels-up`, with the robot propped up so that all four wheels turn freely. It gives one slow order and then stays silent for 3 s, which to the motor board is the same as a dead Pi. Written 2027-01-01 and tried on stand-in boards; not run on the robot. Nothing about the board's own timeout could be found on the web.
- **Done when:** the wheels stop within 0.5 s when the Pi freezes or loses power. It may need a small extra board that cuts the motors when it hears nothing.

### S3
**Drives on with a nearly empty battery.**
- **Seen:** walk 2 began at 10.3 V. Only a throwaway script on the Mac watched it.
- **Cause:** `safety.py` reads the voltage and passes it on, but never acts on it.
- **Built 2027-01-01:** `safety.py` won't set off below 10.8 V, stops when it falls below 10.2 V on the way (the middle one of 5 readings, half a second apart), and then needs 10.8 V again. No reading counts as empty. The page shows why. Both voltages are chosen on the safe side, not measured.
- **On the robot, wheels held (2027-01-01):** reads 10.8 V, just enough to pass, while plugged in. The stand-in test on the robot's own computer: stops 1.1 s after the battery falls to 9.9 V or can't be read. Left to do: measure both voltages, and a real refusal on a low battery.
- **Done when:** the robot itself refuses GO below a set voltage, stops when it falls lower still while driving, and the page says so. The two voltages have to be measured, not guessed.

### S4
**Blind to low things beside and behind it, and it backs up.**
- **Cause:** under 12 cm high only the depth camera sees them, and it looks ahead. Turning after someone close by backs up at 0.15 m/s. Glass and black cloth may be missed in front too.
- **Done when:** it only backs up over floor it has just driven over or seen, and has been tried against a toy, a black bag and a glass door.

### S5
**Someone stepping in front of it was never tried for real.**
- **Seen:** simulated, 80 rooms of reckless driving: 12 bumps with people walking, at up to 0.56 m/s. For real only walls and furniture. Children were around it on walk 2.
- **Done when:** a soft dummy pushed in front of it from the side at walking pace, 20 times at each speed: contact at 0.1 m/s at most. Until then no children near it with GO on.

### S6
**Goes looking anywhere in the house, with no limit.**
- **Seen:** walk 2: with the person 1.7 m away it planned a way of 12 m round the house. Searches last up to 25 s and may lead into rooms nobody has looked at, or to the stairs.
- **Done when:** there is a limit on how far it goes from where GO was pressed and how far it drives without seeing anyone, both set on the page, and it stops there.

### S7
**GO works before anything has been checked.**
- **Seen:** walk 2: GO was on within seconds of the pictures arriving, before link, battery and space had been looked at.
- **Built 2027-01-01:** GO is grey, and refused by the robot itself, until battery, link (8 pictures a second, 0.4 s late at most), lidar, depth camera, motor board and SD card are fine and it can turn all the way round. The page lists what is missing. The card check uses the system's own count of errors, so the present card will probably keep GO grey.
- **On the robot, wheels held (2027-01-01):** with the real sensors GO was refused, naming "no room to turn: something 24 cm from its middle" and "the SD card is damaged (73 errors)". Left to do: the same on the page, and a GO that is accepted.
- **Done when:** GO stays grey until battery, link, lidar, depth and card are fine and there is room to turn, and the page names what is missing.

### S8
**Older programs drive without the safety program.**
- **Seen:** read in the code 2027-01-01. `follow_bot.py`, `tools/stop_test.py`, `tools/lidar_calibrate.py` and Yahboom's own app talk to the motor board directly. None of them knows about drops, the battery or what is needed before GO.
- **Done when:** ours go through `safety.py` or are gone, and Yahboom's app can't run at the same time.

## Following

### F1
**Stops for things that have gone, such as old footsteps.**
- **Seen:** walk 2: blocked for about 23 s at 118 s and about 20 s at 323 s. The person had walked through both spots 6 s before. For the second, lidar and depth were saved, and show nothing there.
- **Seen again:** first drive by hand, 2027-01-01, at 37, 42 and 47 s: about 7 s held back by something low 0.36 m ahead, last seen 20 to 29 s before. The camera picture shows a clear floor. Recorded whole: `playback.py` on `20270102-125317`.
- **Cause:** in `obstacles.py` a low thing that is gone is ignored while the camera looks at the spot, but not deleted. Closer than 0.65 m the camera can't see the spot, and the memory counts again for up to 60 s.
- **Reproduce:** `tools/ghost_check.py` stops for a foot seen for 0.1 s, 20 s ago.
- **Careful:** a toy that flickers, or is hidden behind a leg for a moment, must not be forgotten.
- **Done when:** `ghost_check.py` says ok twice, and `safety_sim.py` has no more bumps into low things than before.

### F2
**Turns away from the person it can see, and loses them.**
- **Seen:** walk 2: 25 of the 56 times it stopped being sure of them, it had just turned away from them. From 155 to 210 s it did little else, on one spot. Walk 1, before the planner: 0 of 11.
- **Cause:** when the route leaves the direction to the person by more than `ROUND` (46 degrees), `follow.py` looks along the route. Then they are out of the picture, so it turns back, and so on. It gets worse when the route is a long way round (25 s of walk 2).
- **Done when:** 2 of 50 at most in `tools/drive_report.py`. It waits and watches rather than take a far longer way, and once it has chosen to go round something it finishes that.

### F3
**Stands blocked without trying another way.**
- **Seen:** the same two waits as F1. The planner kept asking for 0.5 m/s straight ahead.
- **Cause:** the planner has a map of its own and never hears that the safety program said no.
- **Done when:** blocked for 1 s, the spot goes on the planner's map and it goes round, or says on the page that it can't.

### F4
**After losing someone round a corner it mostly spins.**
- **Seen:** walk 2: not sure of them for more than 5 s on seven occasions, 165 s of 327 in all, five of them over 20 s. It turned 18 full turns in all.
- **Cause:** likely the search changes its mind about where to look, and drives little. F1 to F3 have to go first: they cause many of these losses.
- **Simulated 2027-01-01** (24 rooms round a block): with a second person about it is sure 21-28% of the time and follows the wrong one 3-5% of it; with one person 28-37% and never. The new backing-up rule makes no difference here.
- **Done when:** round both corners of the kitchen, 8 of 10 tries each: seen again within 10 s.

### F5
**Far slower than it is allowed to go.**
- **Seen:** walk 2: sure of them and too far away for 119 s, it averaged 0.16 m/s with 0.5 allowed. Of that time it was blocked for 34 s, and full speed for only 20 s.
- **Cause:** F1 first. Then `follow.py` slows down too much when they are a little off centre (8 degrees off: a quarter less), and eases off over 60 cm before it is there. The top speed was left at 0.5; 0.7 is the most.
- **Done when:** sure of them, more than 0.5 m too far and nothing in the way: 80% of the top speed.

### F6
**Loses people who come close.**
- **Seen:** the three losses of 2026-12-31 while following, at 0.7-1.3 m; walk 2 at 31 s, when they came to 0.6 m. Camera at 10 cm, only legs in view.
- **Done when:** someone walking up to it and past it at 0.5 m is held in 8 of 10 tries.

### F7
**Can't drive sideways.**
- **Seen:** told 0.2 m/s, it moves 1-2 cm where the wheels report 15, and swings round. Switched off in `follow.py` (`SIDE_TOP = 0`).
- **First:** do the rollers turn freely, are they clean, is the weight even on all four wheels?
- **Done when:** `pi.sh turn-test slide` shows 80% of the distance. Nothing needs it for now.

## Recognising

### R1
**Can take someone else for the target.**
- **Seen:** counter-top tests: green on the wrong person for 7.7 s and for 2.3 s, both since fixed and replayed, not proven live. Simulated corners with a second person: wrong 3.9% of the time. Walk 2 has too few pictures to say (I2).
- **Done when:** a whole recorded walk with three people, checked picture by picture, has no green on the wrong person for longer than 0.5 s.

### R2
**An adult and a child together are one box.**
- **Seen:** walk 2 at 233 and 276-280 s. At 236 s the orange box went to a crawling child while the person stood in plain view.
- **Done when:** both are found apart in the saved clips `0101-162524` and `0101-162607`, or the box is marked as more than one person.

### R3
**Follows people only, not things.**
- **Seen:** the goal is "follow <anything>". The finder is Apple's, for people. Qwen can point at a thing in one picture, but nothing tracks it.
- **Done when:** decided whether v1 needs this. If so, "follow the red ball" holds on to it for a minute.

### R4
**Nobody knows if it recognises a toddler.**
- **Seen:** simulated only: sure of them 35-47% of the time.
- **Done when:** measured with the wheels locked. Following one comes after S1 to S5, never before.

## Robot, link and tools

### I1
**The SD card is failing.**
- **Seen:** repaired in November with 68 lost pieces. Files read differently from one time to the next on 2027-01-01, and two system folders are damaged since (`/etc/cron.hourly`, `cron.daily`). The follow bot's files were still the same as on the Mac.
- **Worse, evening of 2027-01-01:** 73 errors counted by the system, new ones at every start, and the card fell back to a slower speed. The camera's main library (`~/pyorbbecsdk/install/lib/libOrbbecSDK.so.1.10.16`) reads differently every time, half a megabyte of it garbage, so **the camera no longer starts from the card**. A good copy is in `pi_backup/camera-software-20270101.tgz`.
- **Until there is a new card,** run from memory: `REMOTE_DIR=/dev/shm/rosmaster`, and on the robot `ORBBEC_SDK` and `LD_LIBRARY_PATH` set to the folder with the good copy. Gone at every restart.
- **Done when:** the robot runs from a new card. See I7 before making a backup.

### I2
**Most of a drive isn't recorded, and old test clips get deleted.**
- **Seen:** walk 2 has numbers for all of it, pictures for 7 short clips. None of the first long wait or of the dithering. `mac/live.py` keeps the newest 30 clips and there are 30: the next loss, in `live` as well, deletes the oldest.
- **Built 2027-01-01:** `robot/recorder.py`, inside `hub.py`. From GO until 5 s after it: every colour and full depth picture, lidar, gyro, wheels, what was asked, let through and done, and all the Mac said. `tools/pi.sh` fetches it afterwards. `mac/live.py` no longer deletes clips.
- **On the robot, wheels held (2027-01-01):** 55 s with pretend GOs: all 1828 pictures readable, sensors within 47 ms of each other, and played back through `follow.py` all 665 wishes came out the same. Camera and gyro agree to about 20 ms in 7 clips from walk 2.
- **First real drive (2027-01-01):** 215 s, 5693 colour and 5693 depth pictures, all readable, none left out, longest gap 0.09 s. Fetching its 724 MB over Wi-Fi took over 10 minutes (1 to 1.6 MB/s; robot and Mac on the same 2.4 GHz channel, router downstairs). By Ethernet: `PI=pi@192.168.2.2 tools/pi.sh recordings`.
- **Limits:** 3 MB a second, in the robot's memory: about 18 minutes, gone if the robot is switched off before fetching. Fetching went at about 1.8 MB/s, longer than the drive itself. A USB drive on the robot solves both and is used by itself if plugged in (not tried).
- **Done when:** every drive is saved whole (pictures, depth, lidar, what both programs thought), can be played back through the same code, and nothing is deleted without asking.

### I3
**The simulator misses what goes wrong for real.**
- **Seen:** corners: no bumps, found again after 6 s. Walk 2: five losses over 20 s. It has no feet left behind in memory (F1), no stairs, no clutter as in a kitchen, no children round the legs.
- **Done when:** with today's code it shows F1 and F2 by itself.

### I4
**A dropped connection ends the session without saying so.**
- **Seen:** the connection died at 12:42; the page still said "Waiting for the robot" at 16:17.
- **Cause:** `ssh` in `pi.sh` gives up after 6 s without an answer, and nothing starts it again.
- **Done when:** it connects again by itself with GO off, or says plainly that it has to be started again.

### I5
**Wi-Fi stalls for up to 2 s.**
- **Seen:** walk 2: 2.1 s at worst with power saving off. Power saving comes back at every restart.
- **Done when:** power saving stays off after a restart (the user's decision), and the 5 GHz band has been tried.

### I6
**The lidar's USB connection drops out.**
- **Seen:** 2026-11-27 and 2026-12-31. Held since it moved to another port. It stops the robot safely, but everything has to be started again.
- **Done when:** the cable is tied down, and it recovers by itself after being unplugged for 5 s.

### I7
**A new backup overwrites the only good one.**
- **Cause:** `tools/pi.sh backup` writes straight to `pi_backup/robot-files.tgz`, last made on 2026-11-26. With a failing card (I1) a broken backup would replace a good one.
- **Fixed 2027-01-01:** each backup has its date in its name and is read back completely (`tools/backup_check.py`). A file with the same size and date as in the last backup but other contents is named as misread, and the backup is kept as SUSPECT. Tried on a good copy, one with a single wrong bit and one cut short; not yet on the robot.
- **Checked on the robot 2027-01-01, closed:** the new backup has 6467 files, all readable. Where packages carry checksums 2 of 3741 are wrong in it, against 23 in November's: **today's is the better one**, though marked SUSPECT. It now also takes the camera software along, which no backup had.
- **Done when:** each backup gets its own name with the date, and is checked before it counts.

### I8
**Notes and README are out of date in places.**
- **Seen:** the README says v0 only follows slow movement. NOTES still calls the robot's outline an estimate of 30 x 28 cm; it is about 20 x 20.
- **Done when:** both are right again. Checked 2027-01-01: outline, state and links corrected.
