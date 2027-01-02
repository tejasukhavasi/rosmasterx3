# What we have learned

What to know before changing the follow bot. Written 2027-01-01, after the second walk. The story and the numbers
behind it are in [NOTES.md](NOTES.md); what is wrong is in [BUGS.md](BUGS.md).

How sure: **measured** on the robot, **replayed** from its recordings, **simulated**, or **believed** (not checked).

## The robot's body

- The motor board carries out its last order until it gets another one. Whoever drives must also make sure of the stop. (believed: written down with the safety program, never tested on purpose)
- It stops well: 10 cm from 0.7 m/s. It starts slowly: 80% of its speed after 0.6-1.0 s. (measured)
- Told to go straight it drifts about 3 degrees to the right per metre. (measured)
- Wheels on the wrong corners still drive straight, but the robot hardly turns. All four rollers, seen from above, must form an X. (measured)
- Wheel speeds say what the wheels do, not what the robot does. Trust the gyro for turning and the lidar for moving: sideways, the wheels reported 15 cm and it moved 1-2. (measured)
- The gyro counts right turns as positive. (measured)
- The battery fell from 11.9 V to 10.3 V in four and a half hours, nearly all of it standing still and switched on. (measured)

## What its sensors can't see

- **The floor.** The wooden floor gives no depth reading closer than 0.7 m, and only 1-8% of the time up to 1.5 m. So "no reading" can be floor, or nothing at all. (measured)
- **A drop, mostly.** The lidar looks flat, over the edge. The depth camera can see past an edge if something beyond it gives a reading: always on the counter top, never wrongly on the floor (`tools/drop_check.py`). That is one edge, from one spot. (replayed)
- **Low things up close, beside or behind.** Depth starts at about 0.65 m and looks 26 degrees to each side. Under 12 cm high, only memory helps.
- **Dark cloth and glass.** Dark cloth can swallow the lidar's beam. Glass is untested.
- **Faces.** At 10 cm high it sees legs within about 1.5 m, not people. Colour is unreliable too. So: shape, position and movement first, looks second.

## Recognising someone

- Close up, the person finder draws boxes round single legs, and misses legs that are blurred.
- An adult and a child close together become one box. (seen in walk 2)
- Keep the picture from the moment of choosing for good. Compare with that, never only with the last few looks: those drift onto whoever stands in front.
- Someone must look like the target in their own right, not just less unlike than the others.
- Apple Vision settles clear cases fast. Qwen is for the doubtful ones: 0.3 s a question with pictures it knows, about 1 s with new ones.
- Quick turns mix people up, and blur the picture just when it matters.

## Moving

- **Never look away from someone you can see.** In walk 2 the robot had just turned away from the person in 25 of the 56 times it stopped being sure of them.
- **The program that plans and the one that keeps it safe must agree on what is in the way.** When they don't, it stands still and nobody notices: it waited about 20 s, twice, for a way the planner thought was free.
- **A memory needs a way to forget.** Things that had gone came back as soon as the robot was too close to see the spot. It waited for the person's own footsteps.
- A route that is possible isn't always sensible: 12 m round the house to someone 1.7 m away.
- Direction has to be compared round the circle. Facing backwards was off by a full turn, and no test had ever faced backwards.
- A normal walk is 1.1-1.4 m/s and the robot's limit is 0.7. It can't keep up, so it has to lose no time and find people again quickly.
- Top speed is not what slows it: too far away and sure of them, it averaged 0.16 m/s with 0.5 allowed.

## The link and the computers

- Picture taken to target known on the robot: 70-170 ms is normal, with spikes to 2 s. Everything must cope with a picture that is a second late.
- Wi-Fi power saving comes back on at every restart of the robot.
- A marker between pictures must be one that can't turn up inside a picture.
- The SD card and the lidar's USB plug are the two parts that have failed more than once.

## How to work on this

- **The simulator is for safety and for comparing, not for promises.** It said no bumps and found again after 6 s. Walk 2 had five losses longer than 20 s. What it leaves out is what went wrong: feet that move on, children, a cluttered kitchen.
- Record everything, not only losses. The two worst moments of walk 2 left no pictures, and one of the causes could only be worked out from numbers.
- Replay on real recordings before driving, and try each fix on a recording that wasn't used to make it.
- Change one thing between walks, and compare the same numbers each time (`tools/drive_report.py`).
- Check the battery, the link, the card and the space before every drive. GO was pressed before that once already.
- Ask what happens at the edge of the world the robot knows. Stairs were on the list of known gaps since 2026-12-31 and nothing was done about them until the user asked.
