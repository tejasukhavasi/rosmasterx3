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
#   projects/follow/pi.sh scan     4 seconds of lidar readings into pi_reports/scan.txt (stop the follow bot first)
#
# Extra arguments after "run" go to follow_bot.py, e.g.  projects/follow/pi.sh run --no-motors
# Set PI=pi@<ip> if yahboom.local does not resolve.
# Tip: run  ssh-copy-id pi@yahboom.local  once so it stops asking for the password.

PI="${PI:-pi@yahboom.local}"
REMOTE_DIR="/home/pi/Rosmaster/rosmaster"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
OUT="$REPO/pi_reports"
mkdir -p "$OUT"

deploy() {
    scp -q "$HERE"/robot/*.py "$PI:$REMOTE_DIR/" && echo "Copied the follow bot files to $PI"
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
scan)
    deploy || exit 1
    ssh "$PI" "cd $REMOTE_DIR && python3 -u lidar.py" 2>&1 | tee "$OUT/scan.txt"
    echo "Saved pi_reports/scan.txt"
    ;;
*)
    awk 'NR>1 && !/^#/{exit} NR>1' "$0" | sed 's/^# \{0,1\}//'
    ;;
esac
