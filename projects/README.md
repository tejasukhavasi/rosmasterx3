# Projects

Each folder here is one thing the robot learns to do by itself. A project keeps
everything of its own: robot code, Mac code, design, tests and notes.

| Project | What the robot does | State |
|---|---|---|
| [follow](follow/) | Follows a person you point out or describe, without bumping into things | Mac-assisted v0 drives and follows across a room; loses people round corners, can't see stairs |

## Layout of a project

Only `README.md` is needed; add the rest when there is something to put there.

| Path | For |
|---|---|
| `README.md` | What it does, how to run it, what is where |
| `NOTES.md` | Findings, as they came |
| `LEARNINGS.md`, `BUGS.md` | What to know before changing it, and what is wrong: severity, evidence, done when |
| `pi.sh` | Its commands for the robot (deploy, run, ...). `PROJECT=<name> tools/pi.sh <command>` reaches it too |
| `robot/` | Runs on the Raspberry Pi |
| `mac/` | Runs on the Mac |
| `tools/` | Tests, measurements and benchmarks |
| `architecture/architecture.yaml` | The design, with a version number. `tools/draw_architecture.py` draws it |

## Sharing between projects

A project doesn't import from another project. When a second project needs
something, move it out to a shared folder then, shaped by two real uses. Likely
first: the lidar and depth camera readers (`follow/robot/lidar.py`,
`orbbec_camera.py`), the person finder and the Qwen helper (`follow/mac/`).

Recordings and reports go to `pi_reports/` and Python packages to `.venv/`, both at
the top of the repo and not in git.
