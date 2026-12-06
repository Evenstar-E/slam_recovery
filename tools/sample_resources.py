"""Observe selected Linux processes using the same monotonic clock as ROS receipts."""

import argparse
import json
import os
from pathlib import Path
import time


def counters(pid):
    base = Path("/proc") / str(pid)
    try:
        stat = (base / "stat").read_text().rsplit(")", 1)[1].split()
        try:
            lines = (base / "smaps_rollup").read_text().splitlines()
        except (FileNotFoundError, PermissionError):
            lines = []
    except FileNotFoundError:
        return None
    mem = {}
    for line in lines:
        key, _, value = line.partition(":")
        if key in ("Pss", "SwapPss"):
            mem[key] = int(value.split()[0])
    return dict(start_tick=int(stat[19]), cpu_ticks=int(stat[11]) + int(stat[12]),
                rss_kib=int(stat[21]) * os.sysconf("SC_PAGE_SIZE") // 1024,
                pss_kib=mem.get("Pss"), swap_pss_kib=mem.get("SwapPss"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("process", nargs="+", metavar="LABEL=PID")
    parser.add_argument("--interval", type=float, default=.25)
    args = parser.parse_args()
    if args.interval <= 0:
        parser.error("interval must be positive")
    processes = dict(arg.split("=", 1) for arg in args.process)
    processes = {label: int(pid) for label, pid in processes.items()}
    with args.output.open("x", encoding="utf-8", buffering=1) as stream:
        try:
            while True:
                begin = time.monotonic_ns()
                data = {label: counters(pid) for label, pid in processes.items()}
                if all(row is None for row in data.values()):
                    break
                stream.write(json.dumps(dict(monotonic_ns=(begin + time.monotonic_ns()) // 2,
                                             cpu_tick_hz=os.sysconf("SC_CLK_TCK"), processes=data)) + "\n")
                time.sleep(args.interval)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
