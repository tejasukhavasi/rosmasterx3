#!/bin/bash
# Looks after the robot from the Mac: diagnostics, backup, repair, camera setup.
# Run from anywhere:
#
#   tools/pi.sh diag     collect hardware info from the robot into pi_reports/diag.txt
#   tools/pi.sh lidar    identify the lidar on /dev/rplidar into pi_reports/lidar.txt
#   tools/pi.sh depth-setup  build Orbbec's depth-camera SDK on the robot and test it (10+ minutes,
#                          needs internet on the robot). Log in pi_reports/depth_setup.txt
#   tools/pi.sh backup   copy the robot's own files (Yahboom app, motor library, device rules) to pi_backup/
#   tools/pi.sh repair   step 1 of the SD-card repair: report the damage, schedule a disk check, reboot
#   tools/pi.sh repair2  step 2, after the reboot: fix the package database and the compiler
#   tools/pi.sh health   check the robot's SD card for corrupted system files (several minutes)
#   tools/pi.sh probe    list the AI frameworks and model files on the robot (pi_reports/probe.txt)
#   tools/pi.sh depth-snap   save a colour picture and a depth picture taken together (pi_reports/depth_snap/)
#   tools/pi.sh depth-test   run just the depth test (seconds). Summary in pi_reports/depth_test.txt
#
# Every other command goes to the project named in PROJECT (follow, unless you say otherwise),
# e.g.  tools/pi.sh run   is   projects/follow/pi.sh run
# Set PI=pi@<ip> if yahboom.local does not resolve.
# Tip: run  ssh-copy-id pi@yahboom.local  once so it stops asking for the password.

PI="${PI:-pi@yahboom.local}"
REPO="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$REPO/pi_reports"
PROJECT="${PROJECT:-follow}"
mkdir -p "$OUT"
export PI

case "$1" in
backup)
    # Copy the robot-specific files to the Mac (read-only on the robot). Not a full disk image.
    # Every backup gets a name of its own and only counts once it has been checked.
    B="$REPO/pi_backup"; mkdir -p "$B"
    old="$(ls "$B"/robot-files*.tgz 2>/dev/null | grep -v SUSPECT | xargs -I{} stat -f '%m {}' "{}" | sort -n | tail -1 | cut -d' ' -f2-)"
    when="$(date +%Y%m%d-%H%M%S)"; new="$B/robot-files-$when.tgz"
    ssh "$PI" 'cd / && tar czf - --ignore-failed-read --warning=no-file-changed \
        home/pi/Rosmaster etc/udev/rules.d boot/firmware/config.txt boot/firmware/cmdline.txt \
        usr/local/lib/python3.11/dist-packages \
        home/pi/pyorbbecsdk/install/lib home/pi/pyorbbecsdk/sdk/lib/arm64 \
        $(cd / && ls -d home/pi/*.sh home/pi/*.py home/pi/Version.txt home/pi/.bashrc home/pi/.config/autostart 2>/dev/null) 2>/dev/shm/backup_errors.txt; \
        echo "--- tar errors:" >&2; cat /dev/shm/backup_errors.txt >&2' > "$new.part"
    python3 "$REPO/tools/backup_check.py" "$new.part" ${old:+"$old"}
    case $? in
    0) mv "$new.part" "$new"; echo "Good: $new" ;;
    2) mv "$new.part" "$B/robot-files-$when-SUSPECT.tgz"; echo "Kept as SUSPECT: see the files above. Older backups are untouched." ;;
    *) mv "$new.part" "$new.broken"; echo "This backup is no good. Older backups are untouched."; exit 1 ;;
    esac
    ssh "$PI" 'pip list 2>/dev/null; echo ---; dpkg --get-selections 2>&1 | head -3000; echo ---; ls -la ~ ; du -sh ~/* 2>/dev/null' > "$B/inventory-$when.txt"
    ls -lh "$B"
    ;;
repair|repair2)
    n=1; [ "$1" = "repair2" ] && n=2
    scp -q "$REPO/tools/pi_repair.sh" "$PI:/tmp/" || exit 1
    ssh "$PI" 'pkill -INT -f "python3.*[f]ollow_bot" && sleep 2'
    ssh -tt "$PI" "bash /tmp/pi_repair.sh $n" 2>&1 | tee "$OUT/repair$n.txt"
    echo "Saved pi_reports/repair$n.txt"
    ;;
health)
    # Looks for a failing SD card / power problems: corrupted system files, disk and voltage errors.
    ssh -tt "$PI" 'echo "== power/throttle (0x0 is good)"; vcgencmd get_throttled; vcgencmd measure_temp
echo "== disk"; df -h / | tail -1; mount | grep " / "
echo "== kernel errors"; sudo dmesg | grep -iE "mmc|ext4|i/o error|under-?voltage|segfault" | tail -25
echo "== corrupted packaged files (this takes several minutes)"
dpkg -s debsums >/dev/null 2>&1 || sudo apt-get install -y -qq debsums
sudo debsums -s 2>&1 | head -200; echo "== done"' 2>&1 | tee "$OUT/health.txt"
    echo "Saved pi_reports/health.txt"
    ;;
probe)
    ssh "$PI" 'python3 - <<PY
import importlib
for m in ("torch","torchvision","tensorflow","tflite_runtime","onnxruntime","mediapipe","ultralytics","ncnn","openvino","scipy","sklearn","filterpy","PIL"):
    try:
        mod = importlib.import_module(m); print("have", m, getattr(mod, "__version__", "?"))
    except Exception as e:
        print("no  ", m, "-", str(e).splitlines()[0][:70])
import cv2
print("cv2", cv2.__version__, "dnn" , hasattr(cv2, "dnn"), "trackers:", [n for n in dir(cv2) if n.startswith("Tracker")], "legacy:", hasattr(cv2, "legacy"))
PY
echo "== model files"; find ~ /usr/share /opt -maxdepth 6 \( -name "*.pt" -o -name "*.onnx" -o -name "*.tflite" -o -name "*.caffemodel" -o -name "*.weights" -o -name "*.param" -o -name "*.pb" -o -name "*.h5" \) -size +100k 2>/dev/null | xargs -r ls -la 2>/dev/null | awk "{print \$5, \$NF}" | head -60
echo "== cpu / memory"; nproc; free -m | head -2; df -h / | tail -1' 2>&1 | tee "$OUT/probe.txt"
    echo "Saved pi_reports/probe.txt"
    ;;
depth-snap)
    scp -q "$REPO/tools/depth_snap.py" "$PI:/tmp/" || exit 1
    ssh "$PI" 'pkill -INT -f "python3.*[f]ollow_bot" && sleep 2'
    ssh "$PI" 'PYTHONPATH=$HOME/pyorbbecsdk/install/lib python3 -u /tmp/depth_snap.py 2>&1' | grep "^##\|Traceback\|Error" | cut -c1-200
    mkdir -p "$OUT/depth_snap" && scp -q "$PI:/tmp/depth_snap/*" "$OUT/depth_snap/" && echo "Saved to pi_reports/depth_snap/"
    ;;
depth-test)
    scp -q "$REPO/tools/depth_test.py" "$PI:/tmp/" || exit 1
    ssh "$PI" 'pkill -INT -f "python3.*[f]ollow_bot" && sleep 2'
    ssh "$PI" 'rm -f /tmp/depth.png; PYTHONPATH=$HOME/pyorbbecsdk/install/lib python3 -u /tmp/depth_test.py 2>&1' > "$OUT/depth_test_full.txt"
    grep "^##\|Traceback\|Error\|error\]" "$OUT/depth_test_full.txt" | grep -v usb_request_cancel | cut -c1-200 | tee "$OUT/depth_test.txt"
    scp -q "$PI:/tmp/depth.png" "$OUT/" 2>/dev/null && echo "Saved pi_reports/depth.png"
    ;;
depth-setup)
    scp -q "$REPO/tools/depth_setup.sh" "$REPO/tools/depth_test.py" "$PI:/tmp/" || exit 1
    ssh -tt "$PI" "bash /tmp/depth_setup.sh" 2>&1 | tee "$OUT/depth_setup.txt"
    scp -q "$PI:/tmp/depth.png" "$OUT/" 2>/dev/null && echo "Saved pi_reports/depth.png"
    echo "Saved pi_reports/depth_setup.txt"
    ;;
lidar)
    scp -q "$REPO/tools/lidar_probe.py" "$PI:/tmp/" && ssh "$PI" "python3 -u /tmp/lidar_probe.py" 2>&1 | tee "$OUT/lidar.txt"
    echo "Saved pi_reports/lidar.txt"
    ;;
diag)
    ssh "$PI" 'bash -s' > "$OUT/diag.txt" 2>&1 <<'REMOTE'
echo "== serial devices"; ls -l /dev/serial/by-id/ /dev/myserial /dev/rplidar /dev/ydlidar /dev/ttyUSB* /dev/ttyACM* /dev/ttyAMA* 2>&1
echo "== lsusb"; lsusb
echo "== udev rules"; ls /etc/udev/rules.d/; grep -h -iE "lidar|serial|ttyUSB" /etc/udev/rules.d/* 2>/dev/null
LIB=$(python3 -c "import Rosmaster_Lib; print(Rosmaster_Lib.__file__)" 2>&1)
echo "== Rosmaster_Lib: $LIB"   # may live inside a zipped .egg, so ask Python instead of grep
python3 -c "
import inspect, Rosmaster_Lib
R = Rosmaster_Lib.Rosmaster
print('init:', inspect.signature(R.__init__))
print('lidar-like methods:', [n for n in dir(R) if any(k in n.lower() for k in ('lidar', 'laser', 'scan'))] or '(none)')
print('all methods:', [n for n in dir(R) if not n.startswith('_')])
" 2>&1
echo "== python"; python3 --version; python3 -c "import cv2; print('cv2', cv2.__version__, cv2.__file__)" 2>&1
echo "== lidar-related files in home"; ls ~ ; find ~ -maxdepth 4 -iname "*lidar*" 2>/dev/null | head -20
echo "== recent tty kernel messages"; dmesg 2>/dev/null | grep -iE "tty|cp210|ch34" | tail -15
echo "== system"; uname -a; cat /etc/os-release | head -3
REMOTE
    echo "Saved pi_reports/diag.txt"
    ;;
*)
    P="$REPO/projects/$PROJECT/pi.sh"
    [ -n "$1" ] && [ -x "$P" ] && exec "$P" "$@"
    awk 'NR>1 && !/^#/{exit} NR>1' "$0" | sed 's/^# \{0,1\}//'
    [ -n "$1" ] || for p in "$REPO"/projects/*/pi.sh; do echo; "$p"; done
    ;;
esac
