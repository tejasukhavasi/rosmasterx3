#!/bin/bash
# Runs ON THE ROBOT (projects/follow/pi.sh xbox-pair). Makes the robot's Bluetooth know the Xbox controller. Once is enough.
known() { bluetoothctl devices | grep -i "xbox" | awk '{print $2}' | head -1; }
ready() { bluetoothctl info "$1" | grep -q "Connected: yes"; }

m="$(known)"
if [ -n "$m" ] && bluetoothctl info "$m" | grep -q "Paired: yes"; then
    echo "The robot knows a controller already ($m). Press its Xbox button."
    for i in $(seq 1 20); do ready "$m" && { echo "Connected."; exit 0; }; sleep 1; done
    echo "It didn't connect. To pair it again, first run this on the robot:  bluetoothctl remove $m"
    exit 1
fi
echo "Switch the controller on with the Xbox button. Then hold the small pair button on its top edge for 3 seconds,"
echo "until the Xbox button flashes quickly. Looking for it for a minute..."
bluetoothctl --timeout 60 scan on >/dev/null 2>&1 &
scan=$!
for i in $(seq 1 60); do m="$(known)"; [ -n "$m" ] && break; sleep 1; done
[ -n "$m" ] || { kill $scan 2>/dev/null; echo "No Xbox controller found. Is its button flashing quickly? Then run this again."; exit 1; }
echo "Found $m"
bluetoothctl --agent NoInputNoOutput --timeout 20 pair "$m" | grep -iE "success|fail|error"
bluetoothctl trust "$m" | grep -iE "succeeded|fail"        # so that it may connect by itself from now on
ready "$m" || bluetoothctl --timeout 15 connect "$m" | grep -iE "success|fail|error"
kill $scan 2>/dev/null
for i in $(seq 1 10); do ready "$m" && { echo "Connected."; sleep 2; exit 0; }; sleep 1; done
echo "Paired, but not connected. Press the Xbox button, then run  tools/pi.sh xbox-look"
exit 1
