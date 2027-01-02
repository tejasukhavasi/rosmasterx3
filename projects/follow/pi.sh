#!/bin/bash
# The follow project's robot commands, run from the Mac. Also reachable as tools/pi.sh <command>.
#
#   projects/follow/pi.sh deploy   copy the project's robot/ files to the robot
#   projects/follow/pi.sh run      deploy, then run the follow bot; its log is saved in pi_reports/follow.log
#   projects/follow/pi.sh snap     save a camera frame from the running follow bot to pi_reports/
#   projects/follow/pi.sh calibrate  check the lidar's forward direction: the robot drives 12 cm forward and back,
#                          so give it 50 cm of clear floor all round. Saved in pi_reports/calibrate.txt
#   projects/follow/pi.sh stop-test [speeds]  measure real speed and stopping distance. Drives! Needs 3 m of clear
#                          floor and a wall ahead; "stop-test look" checks the space without moving. Saved in pi_reports/stop_test-<time>.txt and .json
#   projects/follow/pi.sh record [secs]  record colour + depth + lidar for a few seconds (pi_reports/rec-<time>/)
#   projects/follow/pi.sh live ["who to follow"]  the robot's view on this Mac at http://127.0.0.1:6530, tracked live;
#                          the target's position goes back to the robot. The wheels stay locked
#   projects/follow/pi.sh follow ["who to follow"]  the same, and the robot MOVES once you press GO on the page
#                          Every drive is recorded whole and fetched afterwards. RECORD=1 before live or follow: all the time
#   projects/follow/pi.sh drive    you drive the robot with this Mac's keys, seeing only what it senses, at http://127.0.0.1:6531
#                          It MOVES once you press GO on the page and hold a key. Recorded like a follow drive
#   projects/follow/pi.sh drive-locked  the same with the wheels locked: shows what it would do
#   projects/follow/pi.sh xbox-pair  once: makes the robot know your Xbox controller, then shows what the controller says
#   projects/follow/pi.sh xbox-look [secs]  only shows what the controller says, and how steadily. Nothing moves
#   projects/follow/pi.sh xbox ["task" "another task" ...]  you drive with the controller, walking beside the robot. It MOVES once you
#                          press Menu, hold a trigger and push a stick. It needs no Mac and no Wi-Fi: closing this window or losing
#                          the Wi-Fi does NOT stop it. Ctrl+C here does, and fetches the recordings
#   projects/follow/pi.sh xbox-locked ["task" ...]  the same with the wheels locked
#   projects/follow/pi.sh xbox-stop  ends it from any window; then fetch with "recordings"
#   projects/follow/pi.sh recordings  fetch recordings still on the robot into pi_reports/recordings/, check them, and only
#                          then remove them from the robot. Look at them with tools/playback.py
#   projects/follow/pi.sh follow-check  invents a target and checks what the robot would do. The wheels stay locked
#   projects/follow/pi.sh safety-check  break v0's safety program on purpose, on stand-in motors. Nothing moves
#   projects/follow/pi.sh safety-look [secs]  run it on the real sensors without driving: what it sees and would do
#   projects/follow/pi.sh safety-drive [speed]  DRIVES at a wall 1.5-3 m ahead and must stop by itself. 0.3 m/s unless given
#   projects/follow/pi.sh turn-test [rad/s ...]  TURNS on the spot, left and right, and compares what was asked with
#                          the gyro and each wheel. Needs half a metre free all round
#   projects/follow/pi.sh turn-test slide [deg]  turns left by deg, drives 1 m ahead, then tries to slide sideways
#   projects/follow/pi.sh silent-test wheels-up  TURNS THE WHEELS for up to 4 s: one order, then silence. Does the motor
#                          board stop by itself when the Pi dies? Prop the robot up first, all four wheels free
#   projects/follow/pi.sh scan     4 seconds of lidar readings into pi_reports/scan.txt (stop the follow bot first)
#
# Extra arguments after "run" go to follow_bot.py, e.g.  projects/follow/pi.sh run --no-motors
# Set PI=pi@<ip> if yahboom.local does not resolve.
# Tip: run  ssh-copy-id pi@yahboom.local  once so it stops asking for the password.

PI="${PI:-pi@yahboom.local}"
REMOTE_DIR="${REMOTE_DIR:-/home/pi/Rosmaster/rosmaster}"    # /dev/shm/rosmaster spares a failing SD card
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
OUT="$REPO/pi_reports"
mkdir -p "$OUT"

deploy() {
    scp -q "$HERE"/robot/*.py "$PI:$REMOTE_DIR/" && echo "Copied the follow bot files to $PI"
}

# Recordings live in the robot's memory (or on a USB drive) until they are here. One is removed there only once its
# copy here has the same checksums. Ctrl+C is fine: fetched parts are kept, and "recordings" goes on from there.
fetch() {
    local d n to
    ssh "$PI" 'for i in 1 2 3 4 5 6 7 8 9 10; do pgrep -f "^python3.*hub\.py" >/dev/null || break; sleep 1; done; ls -d /dev/shm/drives/*/ /media/*/*/drives/*/ 2>/dev/null' | tr -d '\r' | while read -r d; do
        n="$(basename "$d")"; to="$OUT/recordings/$n"; mkdir -p "$to"
        echo "Fetching the recording $n ($(ssh -n "$PI" "du -sh '$d' | cut -f1"))..."
        rsync -a --partial "$PI:$d" "$to/" </dev/null || { echo "Stopped. It is still on the robot: run  tools/pi.sh recordings"; exit 1; }
        if [ "$(ssh -n "$PI" "cd '$d' && md5sum * | sort" | tr -s ' ')" = "$(cd "$to" && md5 -r $(ssh -n "$PI" "ls '$d'") | sort | tr -s ' ')" ]; then
            ssh -n "$PI" "rm -r '$d'"
            "$REPO/.venv/bin/python" "$HERE/tools/playback.py" check "$to"
        else
            echo "The copy of $n differs from the robot's: left there. Run  tools/pi.sh recordings  again"
        fi
    done
}

case "$1" in
deploy)
    deploy
    ;;
run)
    shift
    deploy || exit 1
    # An earlier copy still running (e.g. in another SSH window) holds the camera.
    # Ask it to stop politely (SIGINT) so it can stop the wheels; never kill -9.
    ssh "$PI" 'pkill -INT -f "python3.*[f]ollow_bot" && echo "Stopped a follow bot that was already running" && sleep 2'
    echo "Running on the robot. Ctrl+C here stops it (and the wheels). Log: pi_reports/follow.log"
    # -tt so Ctrl+C reaches the robot and follow_bot.py can stop the motors cleanly.
    ssh -tt "$PI" "cd $REMOTE_DIR && bash kill_rosmaster.sh >/dev/null 2>&1; rm -rf /tmp/follow_frames; python3 -u follow_bot.py --save-frames /tmp/follow_frames $*" 2>&1 | tee "$OUT/follow.log"
    # Bring back the pictures of whatever it took for the toy during this run.
    # Bring back the debug pictures: what it locked onto, and the seconds before each loss.
    R="$OUT/run-$(date +%H%M%S)"; mkdir -p "$R"
    cp "$OUT/follow.log" "$R/" 2>/dev/null
    ssh "$PI" 'tar czf - -C /tmp/follow_frames . 2>/dev/null' | tar xzf - -C "$R" 2>/dev/null
    echo "Saved this run's log and pictures to ${R#$REPO/} ($(ls "$R" | wc -l | tr -d ' ') items)"
    ;;
snap)
    f="$OUT/snap-$(date +%H%M%S).jpg"
    curl -s -m 8 -o "$f" "http://${PI#*@}:6501/snapshot.jpg" && echo "Saved $f" || echo "Could not fetch a frame. Is follow_bot.py running?"
    ;;
record)
    # projects/follow/pi.sh record [seconds] [frames per second] [beep at these seconds, e.g. 10,25,35]
    deploy || exit 1
    scp -q "$HERE/tools/record.py" "$PI:/tmp/" || exit 1
    ssh "$PI" 'pkill -INT -f "python3.*[f]ollow_bot" && sleep 2'
    ssh "$PI" "cd $REMOTE_DIR && python3 -u /tmp/record.py ${2:-12} ${3:-6} $4 2>&1" | grep --line-buffered "^##\|Traceback\|Error" | cut -c1-200
    R="$OUT/rec-$(date +%H%M%S)"; mkdir -p "$R"
    ssh "$PI" 'tar czf - -C /dev/shm/rec .' | tar xzf - -C "$R" && echo "Saved $(ls "$R" | wc -l | tr -d ' ') files to ${R#$REPO/}"
    ;;
calibrate)
    deploy || exit 1
    scp -q "$HERE/tools/lidar_calibrate.py" "$PI:/tmp/" || exit 1
    ssh "$PI" 'pkill -INT -f "python3.*[f]ollow_bot" && sleep 2'
    ssh -tt "$PI" "cd $REMOTE_DIR && bash kill_rosmaster.sh >/dev/null 2>&1; python3 -u /tmp/lidar_calibrate.py" 2>&1 | tee "$OUT/calibrate.txt"
    echo "Saved pi_reports/calibrate.txt"
    ;;
stop-test)
    deploy || exit 1
    shift
    scp -q "$HERE/tools/stop_test.py" "$PI:/tmp/" || exit 1
    ssh "$PI" 'pkill -INT -f "python3.*[f]ollow_bot" && sleep 2; rm -f /dev/shm/stop_test.json'
    R="$OUT/stop_test-$(date +%H%M%S)"
    ssh -tt "$PI" "cd $REMOTE_DIR && bash kill_rosmaster.sh >/dev/null 2>&1; python3 -u /tmp/stop_test.py $*" 2>&1 | tee "$R.txt"
    [ "$1" = look ] && { rm -f "$R.txt"; exit; }
    scp -q "$PI:/dev/shm/stop_test.json" "$R.json" && echo "Saved ${R#$REPO/}.txt and .json"
    ;;
live|follow|follow-check|drive|drive-locked)
    drive=--no-drive; what="The wheels are locked."
    [ "$1" = follow ] && drive= && what="The robot MOVES when you press GO on the page. Stop: the red button, space or Escape."
    [ "$1" = drive ] && drive= && what="The robot MOVES when you press GO on the page and hold a key. Stop: let go, the red button, space or Escape."
    hand=; [[ "$1" = drive* ]] && hand=--hand
    # The robot offers its pictures only to itself; ssh -L brings them here, encrypted.
    deploy || exit 1
    cmd=$1; shift
    # Anything left from a session that lost its Wi-Fi goes first: it would hold the camera and lidar.
    ssh "$PI" 'pkill -INT -f "python3.*([f]ollow_bot|[s]afety|[h]ub)\.py" && sleep 7'
    ssh -tt -o ExitOnForwardFailure=yes -o ServerAliveInterval=2 -o ServerAliveCountMax=3 -L 127.0.0.1:6520:127.0.0.1:6520 "$PI" "cd $REMOTE_DIR && bash kill_rosmaster.sh >/dev/null 2>&1; python3 -u safety.py $drive & sleep 3; python3 -u hub.py $hand ${RECORD:+--record}" \
        </dev/null 2>&1 | grep --line-buffered -v "OpenNI\|\]\[info\]" > "$OUT/live-robot.log" &
    trap 'pkill -f "[s]sh -tt .*-L 127.0.0.1:6520:"; [ "$cmd" = follow-check ] || { sleep 1; fetch; }' EXIT
    echo "The robot's own log: pi_reports/live-robot.log. $what Ctrl+C here stops everything."
    if [ "$cmd" = follow-check ]; then "$REPO/.venv/bin/python" "$HERE/tools/follow_check.py"; exit; fi
    if [ -n "$hand" ]; then "$REPO/.venv/bin/python" "$HERE/mac/drive.py" "$@" 2>&1 | tee "$OUT/live-mac.log"; exit; fi
    HF_HUB_OFFLINE=1 "$REPO/.venv/bin/python" "$HERE/mac/live.py" "$@" 2>&1 | grep --line-buffered -v Warning | tee "$OUT/live-mac.log"
    ;;
recordings)
    fetch
    ;;
xbox-pair)
    deploy || exit 1
    scp -q "$HERE/tools/xbox_pair.sh" "$PI:/tmp/" || exit 1
    ssh -tt "$PI" "bash /tmp/xbox_pair.sh && cd $REMOTE_DIR && python3 -u xbox.py 30"
    ;;
xbox-look)
    deploy || exit 1
    ssh -tt "$PI" "cd $REMOTE_DIR && python3 -u xbox.py ${2:-30}"
    ;;
xbox|xbox-locked)
    drive=; what="The robot MOVES after Menu, while you hold a trigger and push a stick."
    [ "$1" = xbox-locked ] && drive=--no-drive && what="The wheels are locked."
    deploy || exit 1
    shift
    ssh "$PI" 'pkill -INT -f "python3.*([f]ollow_bot|[s]afety|[h]ub)\.py" && sleep 7'
    printf '%s\n' "$@" | ssh "$PI" "cat > /dev/shm/xbox_tasks.txt" || exit 1
    scp -q "$HERE/tools/xbox_run.sh" "$PI:/tmp/" || exit 1
    ssh "$PI" "cd $REMOTE_DIR && bash kill_rosmaster.sh >/dev/null 2>&1; setsid nohup bash /tmp/xbox_run.sh $REMOTE_DIR '$drive' '${RECORD:+--record}' >/dev/shm/xbox.log 2>&1 </dev/null &"
    trap 'echo; echo "Stopping it..."; ssh -o ConnectTimeout=5 "$PI" "pkill -INT -f \"^python3.*hub\.py\"" && fetch || echo "NOT stopped from here: press Menu or B on the controller, or run  tools/pi.sh xbox-stop"; exit' INT
    echo "$what Without this Mac too: closing this window doesn't stop it. Ctrl+C here does."
    echo "Menu: start and stop. Hold a trigger to move. Left stick drives, right stick turns. B: stop. A: that was good. X: that went wrong."
    ssh -o ServerAliveInterval=2 -o ServerAliveCountMax=3 "$PI" 'tail -n +1 -F /dev/shm/xbox.log 2>/dev/null' | grep --line-buffered "^\[xbox\]\|recording\|Traceback\|Error\|no depth\|ready" | tee "$OUT/xbox.log"
    echo "This window lost the robot, but the controller still drives it. To end it: tools/pi.sh xbox-stop"
    ;;
xbox-stop)
    ssh "$PI" 'pkill -INT -f "^python3.*hub\.py" && echo "Stopped" || echo "It wasn'"'"'t running"; sleep 1; pgrep -af "^python3.*(safety|hub)\.py"'
    fetch
    ;;
silent-test)
    [ "$2" = wheels-up ] || { echo "Prop the robot up so that all four wheels turn freely, then run: silent-test wheels-up"; exit 1; }
    scp -q "$HERE/tools/silent_test.py" "$PI:/tmp/" || exit 1
    ssh "$PI" 'pgrep -af "^python3.*(safety|hub|follow_bot|rosmaster_main)\.py"' && { echo "Something else may be using the motors, see above. Stop it first."; exit 1; }
    ssh -tt "$PI" "python3 -u /tmp/silent_test.py wheels-up" 2>&1 | tee "$OUT/silent-test.txt"
    ;;
safety-check|safety-look|safety-drive|turn-test)
    deploy || exit 1
    scp -q "$HERE"/tools/safety_faults.py "$HERE"/tools/safety_drive.py "$HERE"/tools/turn_test.py "$PI:/tmp/" || exit 1
    ssh "$PI" 'pkill -INT -f "python3.*[f]ollow_bot" && sleep 2'
    case "$1" in
    safety-check) run="python3 -u /tmp/safety_faults.py" ;;
    safety-look)  run="python3 -u safety.py --no-drive & sleep 3; python3 -u hub.py --seconds ${2:-20}; kill -INT \$!; sleep 0.5" ;;
    safety-drive) run="python3 -u /tmp/safety_drive.py $2 $3" ;;
    turn-test)    run="python3 -u /tmp/turn_test.py ${*:2}" ;;
    esac
    ssh -tt "$PI" "cd $REMOTE_DIR && bash kill_rosmaster.sh >/dev/null 2>&1; $run" 2>&1 | grep --line-buffered -v "OpenNI" | tee "$OUT/$1.txt"
    ;;
scan)
    deploy || exit 1
    ssh "$PI" "cd $REMOTE_DIR && python3 -u lidar.py" 2>&1 | tee "$OUT/scan.txt"
    echo "Saved pi_reports/scan.txt"
    ;;
*)
    awk 'NR>1 && !/^#/{exit} NR>1' "$0" | sed 's/^# \{0,1\}//'
    ;;
esac
