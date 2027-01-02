#!/bin/bash
# Runs ON THE ROBOT, started by projects/follow/pi.sh xbox and xbox-locked, on its own: no Mac and no Wi-Fi needed.
#     bash xbox_run.sh <folder of the robot's files> <--no-drive or ""> <--record or "">
# When hub.py ends, or crashes, safety.py is ended too. Without wishes from hub.py it stops the wheels within 0.3 s anyway.
cd "$1" || exit 1
python3 -u safety.py $2 & safety=$!
sleep 3
python3 -u hub.py --xbox --tasks /dev/shm/xbox_tasks.txt $3
kill -INT $safety
wait $safety
echo "[xbox] ended"
