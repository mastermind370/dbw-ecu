#!/usr/bin/env python3
"""Extracts flash/RAM usage from `arduino-cli compile` output into JSON."""
from __future__ import annotations

import argparse
import datetime as _dt
import json
import re
import sys

FLASH_RE = re.compile(r"Sketch uses (\d+) bytes \((\d+)%\) of program storage space\. Maximum is (\d+) bytes")
RAM_RE = re.compile(r"Global variables use (\d+) bytes \((\d+)%\) of dynamic memory, "
                    r"leaving (\d+) bytes for local variables\. Maximum is (\d+) bytes")


def parse(text: str) -> dict:
    f = FLASH_RE.search(text)
    r = RAM_RE.search(text)
    if not f or not r:
        raise ValueError("size lines not found in build output")
    return {
        "flash_used_bytes": int(f.group(1)),
        "flash_max_bytes": int(f.group(3)),
        "flash_used_pct": round(100.0 * int(f.group(1)) / int(f.group(3)), 1),
        "ram_static_bytes": int(r.group(1)),
        "ram_max_bytes": int(r.group(4)),
        "ram_static_pct": round(100.0 * int(r.group(1)) / int(r.group(4)), 1),
        "ram_left_for_stack_bytes": int(r.group(3)),
        "warnings": len(re.findall(r"warning:", text)),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("build_output")
    ap.add_argument("--out", default="results/stage2_build.json")
    ap.add_argument("--stage", type=int, default=2)
    a = ap.parse_args(argv)
    with open(a.build_output) as fh:
        text = fh.read()
    try:
        res = parse(text)
    except ValueError as e:
        print("parse_build: %s" % e)
        return 1
    res = {"stage": a.stage, "kind": "build_size",
           "timestamp": _dt.datetime.now().isoformat(timespec="seconds"), **res}
    with open(a.out, "w") as fh:
        json.dump(res, fh, indent=2)
    print("flash %d / %d B (%.1f%%), static RAM %d / %d B (%.1f%%), %d warnings -> %s" % (
        res["flash_used_bytes"], res["flash_max_bytes"], res["flash_used_pct"],
        res["ram_static_bytes"], res["ram_max_bytes"], res["ram_static_pct"], res["warnings"], a.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
