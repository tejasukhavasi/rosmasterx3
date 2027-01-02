#!/usr/bin/env python3
"""Runs on the Mac (tools/pi.sh backup): is this backup of the robot whole, and does it agree with an older one?

    python3 tools/backup_check.py new.tgz [old.tgz]

A file with the same size and the same date in both backups but with different contents was not changed by
anybody: the SD card misread it, now or then. Python packages carry their own checksums, which tell which of the
two is right. Exit code 0: fine, 1: broken, 2: whole, but with files that are wrong or may be.
"""
import base64
import csv
import hashlib
import io
import sys
import tarfile

MUST = ("home/pi/Rosmaster/rosmaster/rosmaster_main.py", "etc/udev/rules.d", "boot/firmware/config.txt",
        "usr/local/lib/python3.11/dist-packages")


def read(path):
    """{name: (size, date, contents' fingerprint)}. Reads every byte, so a cut-off archive shows."""
    out = {}
    with tarfile.open(path, "r:gz") as t:
        for m in t:
            if m.isfile():
                data = t.extractfile(m).read()
                out[m.name] = (m.size, int(m.mtime), hashlib.sha256(data).hexdigest())
                if m.name.endswith(".dist-info/RECORD"):
                    top = m.name.rsplit("/", 2)[0] + "/"
                    for row in csv.reader(io.StringIO(data.decode(errors="replace").replace("\0", ""))):
                        if len(row) > 1 and row[1].startswith("sha256="):
                            try:
                                SUMS[top + row[0]] = base64.urlsafe_b64decode(row[1][7:] + "=" * (-len(row[1][7:]) % 4)).hex()
                            except ValueError:
                                pass
    return out


SUMS = {}                       # what Python packages say their files should be: {name: fingerprint}


def main():
    try:
        new = read(sys.argv[1])
    except (OSError, EOFError, tarfile.TarError) as e:
        raise SystemExit("BROKEN: %s can't be read to the end (%s)" % (sys.argv[1], e))
    lost = [m for m in MUST if not any(n == m or n.startswith(m + "/") for n in new)]
    if lost:
        raise SystemExit("BROKEN: not in the backup: " + ", ".join(lost))
    wrong = [n for n in new if n in SUMS and SUMS[n] != new[n][2]]
    print("%d files, all readable. %d carry a checksum, %d of those are wrong" % (len(new), sum(n in SUMS for n in new), len(wrong)))
    for n in wrong[:20]:
        print("  WRONG (damaged, or changed on purpose): " + n)
    if len(sys.argv) < 3:
        sys.exit(2 if wrong else 0)
    old = read(sys.argv[2])
    both = [n for n in new if n in old]
    odd = [n for n in both if new[n][:2] == old[n][:2] and new[n][2] != old[n][2]]
    print("Compared with %s: %d the same, %d changed, %d new, %d gone"
          % (sys.argv[2].split("/")[-1], sum(new[n] == old[n] for n in both), sum(new[n] != old[n] for n in both) - len(odd), len(new) - len(both), len(old) - len(both)))
    for n in sorted(set(old) - set(new))[:10]:
        print("  gone: " + n)
    fine = [n for n in odd if SUMS.get(n) == new[n][2]]
    if fine:
        print("  %d files were misread in the OLDER backup and are right in this one" % len(fine))
    odd = [n for n in odd if n not in fine and n not in wrong]
    for n in odd[:20]:
        print("  MISREAD, now or then, can't tell which: " + n)
    if odd or wrong:
        sys.exit(2)


if __name__ == "__main__":
    main()
