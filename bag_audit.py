"""Offline, read-only timing diagnostics for finalized rosbag2 SQLite files."""
import argparse
import json
import math
from pathlib import Path
import sqlite3
import statistics
import struct
import sys

STAMPED = {
    "sensor_msgs/msg/" + msg for msg in
    ("Image", "CompressedImage", "PointCloud2", "Imu", "LaserScan", "NavSatFix")
} | {"nav_msgs/msg/Odometry", "geometry_msgs/msg/PoseStamped",
     "geometry_msgs/msg/PointStamped"}


def stamp(prefix):
    """Extract only a leading Time from a known Header-first CDR message."""
    if not prefix or len(prefix) < 12 or prefix[:2] not in (b"\0\0", b"\0\1"):
        return None
    seconds, sub = struct.unpack_from(">iI" if prefix[1] == 0 else "<iI", prefix, 4)
    if sub >= 10**9:
        return None
    return seconds * 10**9 + sub


def summarize(times, factor=1.5):
    gaps = [right - left for left, right in zip(times, times[1:])]
    positive = sorted(g for g in gaps if g > 0)
    typical = statistics.median(positive) if positive else None
    span = times[-1] - times[0] if times else 0
    backwards = sum(g < 0 for g in gaps)
    return {
        "samples": len(times),
        "zero_stamps": times.count(0),
        "repeated": gaps.count(0),
        "backwards": backwards,
        "rate_hz": len(gaps) * 1e9 / span if span > 0 and not backwards else None,
        "positive_median_ms": typical / 1e6 if typical else None,
        "positive_p95_ms": positive[math.ceil(.95 * len(positive)) - 1] / 1e6
        if positive else None,
        "max_positive_ms": positive[-1] / 1e6 if positive else None,
        "long_gaps": sum(g > factor * typical for g in positive) if typical else None,
    }


def audit(parts, names=False, factor=1.5):
    """Caller supplies split files in recording order. Never reorder timestamps."""
    if not math.isfinite(factor) or factor <= 1:
        raise ValueError("gap factor must be finite and greater than one")
    parts = [Path(p).resolve(strict=True) for p in parts]
    if not parts or len(set(parts)) != len(parts):
        raise ValueError("select distinct DB3 files in recording order")
    groups = {}
    for path in parts:
        if path.suffix.lower() != ".db3" or not path.is_file():
            raise ValueError("only finalized .db3 files are supported")
        db = sqlite3.connect(path.as_uri() + "?mode=ro&immutable=1", uri=True)
        try:
            db.execute("PRAGMA trusted_schema=OFF")
            db.execute("PRAGMA query_only=ON")
            topics = db.execute(
                "SELECT id,name,type,serialization_format FROM topics ORDER BY id")
            by_id = {}
            for tid, name, msg, fmt in topics:
                key = (name, msg, fmt)
                by_id[tid] = groups.setdefault(key, {
                    "times": [], "header": [], "bad": 0,
                    "decode": msg in STAMPED and fmt == "cdr"})
            for tid, ns, head in db.execute(
                    "SELECT topic_id,timestamp,substr(data,1,12) FROM messages ORDER BY id"):
                if tid not in by_id or type(ns) is not int:
                    raise ValueError("invalid topic reference or timestamp")
                group = by_id[tid]
                group["times"].append(ns)
                if group["decode"]:
                    t = stamp(head)
                    if t is None:
                        group["bad"] += 1
                    else:
                        group["header"].append(t)
        finally:
            db.close()
    result = []
    for index, ((name, msg, fmt), row) in enumerate(groups.items(), start=1):
        entry = {"channel": index, "record": summarize(row["times"], factor),
                 "header": summarize(row["header"], factor) if row["decode"] else None,
                 "invalid_headers": row["bad"]}
        if names:
            entry.update(topic=name, message_type=msg, serialization=fmt)
        result.append(entry)
    return {"format_version": 1, "parts": len(parts), "gap_factor": factor,
            "channels": result}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("parts", nargs="+", type=Path, help="DB3 files in recording order")
    ap.add_argument("--names", action="store_true", help="include original topic names and types")
    ap.add_argument("--factor", type=float, default=1.5)
    ap.add_argument("--out", type=Path, help="write a new JSON file instead of stdout")
    args = ap.parse_args(argv)
    try:
        result = audit(args.parts, args.names, args.factor)
        text = json.dumps(result, indent=2, ensure_ascii=True, allow_nan=False)
        if args.out:
            with args.out.open("x", encoding="utf-8") as target:
                target.write(text + "\n")
        else:
            print(text)
    except (OSError, sqlite3.Error, ValueError, TypeError) as exc:
        print(f"audit failed: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
