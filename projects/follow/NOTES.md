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
