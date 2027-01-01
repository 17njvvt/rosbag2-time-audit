"""Offline, read-only timing diagnostics for finalized rosbag2 SQLite and MCAP files."""
import argparse
from html import escape
import re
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


def inputs(paths):
    """Check names without sorting away evidence of an out-of-order split."""
    paths = [Path(p).resolve(strict=True) for p in paths]
    warnings = []
    if len(paths) == 1 and paths[0].is_dir():
        root = paths[0]
        try:
            import yaml
        except ImportError:
            raise ValueError("directory mode requires PyYAML") from None
        try:
            meta = root / "metadata.yaml"
            if meta.stat().st_size > 8_000_000 or meta.resolve().parent != root:
                raise ValueError("unexpected metadata file")
            listed = yaml.safe_load(meta.read_text(encoding="utf-8-sig"))[
                "rosbag2_bagfile_information"]["relative_file_paths"]
        except (yaml.YAMLError, TypeError, KeyError, RecursionError):
            raise ValueError("invalid rosbag2 metadata") from None
        if not isinstance(listed, list):
            raise ValueError("expected a list of split files")
        paths = []
        for i, name in enumerate(listed, 1):
            if not isinstance(name, str) or Path(name).name != name or ":" in name:
                raise ValueError("unsafe split path in metadata")
            path = (root / name).resolve()
            if path.parent != root or not path.is_file():
                raise ValueError(f"missing or invalid split at position {i}")
            paths.append(path)
        if any(p.suffix.lower() in (".mcap", ".db3") and p not in paths
               for p in root.iterdir()):
            warnings.append("Unlisted recording files ignored")
    if not paths or len(set(paths)) != len(paths):
        raise ValueError("choose distinct, nonempty recording inputs")
    extensions = {p.suffix.lower() for p in paths}
    if len(extensions) != 1 or not extensions <= {".db3", ".mcap"}:
        raise ValueError("use one storage format per run (.db3 or .mcap)")
    previous = None
    for index, path in enumerate(paths, 1):
        if not path.is_file():
            raise ValueError("expected a regular file")
        match = re.fullmatch(r"(.*)_(\d+)", path.stem)
        if len(paths) > 1 and not match:
            warnings.append(f"Part {index}: no numeric suffix to check")
        if match and previous:
            if match[1] != previous[1]:
                warnings.append(f"Part {index}: split prefix changed")
            elif int(match[2]) <= int(previous[2]):
                warnings.append(f"Part {index}: non-increasing split number")
            elif int(match[2]) != int(previous[2]) + 1:
                warnings.append(f"Part {index}: possible missing split")
        previous = match
    return paths, warnings


def sqlite_rows(path):
    for suffix in ("-wal", "-journal"):
        side = Path(str(path) + suffix)
        if side.exists() and side.stat().st_size:
            raise ValueError("pending SQLite journal, use a finalized recording")
    db = sqlite3.connect(path.as_uri() + "?mode=ro&immutable=1", uri=True)
    try:
        db.execute("PRAGMA trusted_schema=OFF")
        db.execute("PRAGMA query_only=ON")
        topics = {}
        for tid, name, msg, fmt in db.execute(
                "SELECT id,name,type,serialization_format FROM topics ORDER BY id"):
            if tid in topics or not all(isinstance(x, str) for x in (name, msg, fmt)):
                raise ValueError("invalid topic metadata")
            topics[tid] = (name, msg, fmt)
            yield topics[tid], None, None
        for tid, ns, prefix in db.execute(
                "SELECT topic_id,timestamp,substr(data,1,12) FROM messages ORDER BY id"):
            if tid not in topics or type(ns) is not int:
                raise ValueError("invalid topic reference or timestamp")
            yield topics[tid], ns, prefix
    finally:
        db.close()


def mcap_rows(path):
    try:
        from mcap.reader import NonSeekingReader
    except ImportError:
        raise ValueError("MCAP requires pip install -r requirements.txt") from None
    with path.open("rb") as stream:
        try:
            reader = NonSeekingReader(stream, validate_crcs=True)
            for schema, channel, msg in reader.iter_messages(log_time_order=False):
                key = (channel.topic, schema.name if schema else "", channel.message_encoding)
                yield key, msg.log_time, msg.data[:12]
        except Exception as exc:
            raise ValueError(f"cannot read MCAP ({type(exc).__name__})") from exc


def coverage(times, start, end):
    """Return relative bounds and at most 96 occupancy bins on a shared axis."""
    if not times:
        return None
    first, last = min(times), max(times)
    mask = [0] * 96
    for t in times:
        mask[min(95, (t - start) * 96 // max(end - start, 1))] += 1
    return {"start_ms": (first - start) / 1e6, "end_ms": (last - start) / 1e6,
            "counts": mask}


def audit(parts, names=False, factor=1.5):
    if not math.isfinite(factor) or factor <= 1:
        raise ValueError("gap factor must be finite and greater than one")
    paths, warnings = inputs(parts)
    groups, segments = {}, []
    previous_end = None
    for part, path in enumerate(paths, 1):
        source = mcap_rows if path.suffix.lower() == ".mcap" else sqlite_rows
        low = high = None
        count = 0
        for key, ns, prefix in source(path):
            if key not in groups:
                groups[key] = {"record": [], "header": [], "bad": 0,
                               "decode": key[1] in STAMPED and key[2] == "cdr"}
            if ns is None:
                continue
            low = ns if low is None else min(low, ns)
            high = ns if high is None else max(high, ns)
            count += 1
            row = groups[key]
            row["record"].append(ns)
            if row["decode"]:
                t = stamp(prefix) if isinstance(prefix, bytes) else None
                if t is None:
                    row["bad"] += 1
                else:
                    row["header"].append(t)
        gap = None
        if count == 0:
            warnings.append(f"Part {part}: empty recording")
        else:
            if previous_end is not None:
                gap = (low - previous_end) / 1e6
                if gap < 0:
                    warnings.append(f"Part {part}: overlapping or reversed time range")
            previous_end = high
        segments.append({"part": part, "messages": count, "gap_from_previous_ms": gap})

    result = []
    for index, ((name, msg, fmt), row) in enumerate(groups.items(), 1):
        entry = {"channel": index, "record": summarize(row["record"], factor),
                 "header": summarize(row["header"], factor) if row["decode"] else None,
                 "invalid_headers": row["bad"]}
        if names:
            entry.update(topic=name, message_type=msg, serialization=fmt)
        result.append(entry)
    timelines = {}
    for clock in ("record", "header"):
        streams = [row[clock] for row in groups.values() if row[clock]]
        if not streams:
            continue
        starts, ends = list(map(min, streams)), list(map(max, streams))
        start, end = min(starts), max(ends)
        tracks = [coverage(row[clock], start, end) for row in groups.values()]
        # Subtract in integer nanoseconds before converting to milliseconds.
        overlap_ns = max(0, min(ends) - max(starts))
        timelines[clock] = {"span_ms": (end - start) / 1e6, "tracks": tracks,
                            "common_span_ms": overlap_ns / 1e6 if len(streams) > 1 else None}
    if not any(x["messages"] for x in segments):
        raise ValueError("no messages to audit")
    return {"format_version": 2, "parts": len(paths), "gap_factor": factor,
            "storage": paths[0].suffix.lower()[1:], "segments": segments,
            "warnings": warnings, "channels": result, "timelines": timelines}


def html_report(data):
    """Standalone HTML with escaped labels and no active content."""
    out = ["""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'">
<title>Recording time audit</title><style>
body{margin:auto;padding:4vw;max-width:1050px;background:#f3f6f8;color:#16334a;font:16px/1.5 system-ui}
h1{font-size:2rem;margin:0}h2{margin:2em 0 .3em}table{width:100%;background:white;border-collapse:collapse}
td,th{padding:.7em;text-align:left;border-bottom:1px solid #dde6ea;font-variant-numeric:tabular-nums}
div{overflow:auto}strong{color:#ad421d}small{color:#486479}svg{background:#e3eaef;width:100%;height:26px}
.track{min-width:175px;width:36%}b{color:#006d70;letter-spacing:.1em}td{overflow-wrap:anywhere}
</style><body><b>ROSBAG2 TIME AUDIT &nbsp; / &nbsp; 0.1.0</b><h1>Recording health</h1>"""]
    out.append(f"<p>{data['storage'].upper()} · {data['parts']} parts · "
               f"{len(data['channels'])} channels · gap factor {data['gap_factor']}</p>")
    for warning in data["warnings"]:
        out.append(f"<p><strong>{escape(warning)}</strong></p>")
    out.append("<h2>Split boundaries</h2><table><tr><th>Part<th>Messages<th>Gap (ms)")
    for seg in data["segments"]:
        gap = seg["gap_from_previous_ms"]
        out.append(f"<tr><td>{seg['part']}<td>{seg['messages']}<td>{gap if gap is not None else '—'}")
    out.append("</table>")
    for clock, panel in data["timelines"].items():
        span = panel["span_ms"]
        overlap = panel["common_span_ms"]
        text = "n/a"
        if overlap is not None:
            text = f"{overlap:.6f} ms" if 0 < overlap < 0.001 else f"{overlap:.3f} ms"
        out.append(f"<h2>{clock.title()} time</h2><p>0 to {span:.3f} ms · "
                   f"Common range across populated channels {text}</p>"
                   "<div><table><tr><th>Channel<th>Activity · 96 bins<th>N<th>Repeat"
                   "<th>Back<th>Long<th>Bad headers<th>P95 ms")
        for item, track in zip(data["channels"], panel["tracks"]):
            label = escape(item.get("topic", str(item["channel"])))
            out.append(f"<tr><td>{label}")
            if track is None:
                out.append(f"<td colspan=7>No samples · invalid headers {item['invalid_headers']}")
                continue
            out.append('<td class="track"><svg viewBox="0 0 384 26" preserveAspectRatio="none">')
            for j, number in enumerate(track["counts"]):
                if number:
                    out.append(f'<rect x="{j*4}" width="4" height="26" fill="#007d79">'
                               f'<title>Bin {j+1}: {number}</title></rect>')
            stats = item[clock]
            out.append(f"</svg><br><small>{track['start_ms']:.3f} – {track['end_ms']:.3f} ms"
                       f"</small><td>{stats['samples']}")
            for value in [stats["repeated"], stats["backwards"], stats["long_gaps"],
                          item["invalid_headers"] if clock == "header" else None]:
                out.append("<td>" + (f"<strong>{value}</strong>" if value else
                                     "0" if value == 0 else "—"))
            p95 = stats["positive_p95_ms"]
            out.append("<td>" + ("—" if p95 is None else f"{p95:.3f}"))
        out.append("</table></div>")
    out.append("<p>Teal bins contain samples. Ranges ignore holes. Compare channels only "
               "within a shared clock domain. Gaps do not prove message loss or clock skew.</p></body></html>")
    return "\n".join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("parts", nargs="+", type=Path, help="ordered DB3 or MCAP files, or bag folder")
    ap.add_argument("--names", action="store_true", help="include topic names and types")
    ap.add_argument("--factor", type=float, default=1.5)
    ap.add_argument("--out", type=Path, help="new JSON output")
    ap.add_argument("--html", type=Path, help="new offline HTML output")
    ap.add_argument("--version", action="version", version="0.1.0")
    args = ap.parse_args(argv)
    try:
        targets = [p.resolve() for p in (args.out, args.html) if p]
        if len(set(targets)) != len(targets) or any(p.exists() for p in targets):
            raise ValueError("outputs must be new, distinct files")
        result = audit(args.parts, args.names, args.factor)
        text = json.dumps(result, indent=2, ensure_ascii=True, allow_nan=False)
        if args.html:
            with args.html.open("x", encoding="utf-8") as target:
                target.write(html_report(result))
        if args.out:
            with args.out.open("x", encoding="utf-8") as target:
                target.write(text + "\n")
        elif not args.html:
            print(text)
    except (OSError, sqlite3.Error, ValueError, TypeError, OverflowError) as exc:
        print(f"audit failed: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
