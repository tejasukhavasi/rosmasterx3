#!/usr/bin/env python3
# coding=utf-8
"""
Runs ON THE ROBOT (projects/follow/pi.sh silent-test wheels-up). BUGS.md S2: what do the wheels do when the Pi dies?

To the motor board a dead Pi is silence. So: one order to turn the wheels slowly, then not a single byte for 3 s,
while only listening to the wheel counters. Needs all four wheels off the ground. A second process stops the
wheels after 4 s whatever happens to this one.
"""
import os
import sys
import time

BOARD = "/dev/myserial"
STOP_ORDER = bytes([0xFF, 0xFC, 0x0A, 0x12, 0x01, 0, 0, 0, 0, 0, 0, (0x0A + 0x12 + 0x01 + 0xFF + 0xFC + 5) & 0xFF])
SPEED, SILENT, MOST = 0.10, 3.0, 4.0


def stop_later(parent):
    """The second process: waits, then stops the wheels on a line of its own."""
    import serial
    line = serial.Serial(BOARD, 115200, write_timeout=0.2)
    end = time.monotonic() + MOST
    while time.monotonic() < end and os.getppid() == parent:
        time.sleep(0.02)
    for _ in range(10):
        line.write(STOP_ORDER)
        time.sleep(0.02)
    os._exit(0)


def main():
    if sys.argv[1:] != ["wheels-up"]:
        raise SystemExit("All four wheels have to be off the ground. Then: silent_test.py wheels-up")
    from Rosmaster_Lib import Rosmaster
    bot = Rosmaster(com=BOARD)
    bot.create_receive_threading()
    bot.set_auto_report_state(True, False)
    time.sleep(1.0)
    first = bot.get_motor_encoder()
    if bot.get_battery_voltage() < 5:
        raise SystemExit("The motor board isn't reporting, so this test would show nothing. Nothing was moved.")
    me = os.getpid()
    if os.fork() == 0:
        stop_later(me)
    try:
        time.sleep(0.3)
        rows, t0 = [], time.monotonic()
        bot.set_car_motion(SPEED, 0, 0)             # the only order; from here on silence
        while time.monotonic() - t0 < SILENT:
            rows.append((time.monotonic() - t0, list(bot.get_motor_encoder())))
            time.sleep(0.02)
    finally:
        for _ in range(5):
            bot.set_car_motion(0, 0, 0)
            time.sleep(0.02)
    for a in range(int(SILENT * 2)):
        part = [r for r in rows if a * 0.5 <= r[0] < a * 0.5 + 0.5]
        print("%.1f-%.1f s: the wheels turned by %s counts" % (a * 0.5, a * 0.5 + 0.5, [e - s for s, e in zip(part[0][1], part[-1][1])]))
    last = [r for r in rows if r[0] > SILENT - 0.5]
    went = [abs(e - s) for s, e in zip(first, rows[-1][1])]
    still = all(abs(e - s) <= 2 for s, e in zip(last[0][1], last[-1][1]))
    if max(went) < 10:
        print("RESULT: the wheels never turned, so this says nothing")
    elif still:
        print("RESULT: the board stops the wheels by itself when it hears nothing")
    else:
        print("RESULT: the wheels KEEP TURNING when the board hears nothing. Something else has to stop them (BUGS.md S2)")
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
