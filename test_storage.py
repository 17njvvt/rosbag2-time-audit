"""Generated fixtures only. No ROS installation or network needed."""
import contextlib
import io
import json
from pathlib import Path
import sqlite3
import struct
import tempfile
import unittest

from bag_audit import audit, html_report, main
from example import create

try:
    from mcap.writer import Writer, CompressionType
except ImportError:
    Writer = None
try:
    import yaml
except ImportError:
    yaml = None


class StorageTests(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.root = Path(d.name)
        self.a = self.root / "demo_0.db3"
        self.b = self.root / "demo_2.db3"
        create(self.a, (0, 10, 20))
        create(self.b, (40, 50, 60))

    def query(self, sql):
        with contextlib.closing(sqlite3.connect(self.a)) as db:
            with db:
                db.executescript(sql)

    def test_missing_split(self):
        result = audit([self.a, self.b])
        self.assertIn("missing split", result["warnings"][0])
        self.assertEqual(result["segments"][1]["gap_from_previous_ms"], 20)
        self.assertEqual(result["channels"][0]["record"]["samples"], 6)

    def test_reverse_split(self):
        report = audit([self.b, self.a])
        self.assertEqual(len(report["warnings"]), 2)
        self.assertEqual(report["channels"][0]["record"]["backwards"], 1)

    @unittest.skipUnless(yaml, "install PyYAML")
    def test_metadata(self):
        meta = self.root / "metadata.yaml"
        for files in (["../bad.db3"], ["missing.db3"], [], [self.a.name] * 2):
            meta.write_text(json.dumps({"rosbag2_bagfile_information":
                                        {"relative_file_paths": files}}))
            with self.assertRaises(ValueError):
                audit([self.root])
        meta.write_text("rosbag2_bagfile_information:\n  relative_file_paths: [demo_2.db3, demo_0.db3]")
        self.assertEqual(audit([self.root])["channels"][0]["record"]["backwards"], 1)

    def test_nanosecond_overlap_across_long_span(self):
        # A zero stamp and epoch-scale times must not hide a 1 ns overlap.
        self.query("""UPDATE messages SET timestamp=0 WHERE id=1;
                   UPDATE messages SET timestamp=1700000000000000001 WHERE id>1;
                   INSERT INTO topics VALUES(2,'/other','sensor_msgs/msg/Imu','cdr');
                   INSERT INTO messages VALUES(4,2,1700000000000000000,x'ff');
                   INSERT INTO messages VALUES(5,2,1700000000000000002,x'ff');""")
        report = audit([self.a])
        self.assertEqual(report["timelines"]["record"]["common_span_ms"], 0.000001)
        self.assertIsNone(report["timelines"]["header"]["common_span_ms"])
        self.assertIn("0.000001 ms", html_report(report))

    def test_two_clocks_two_channels(self):
        self.query("""INSERT INTO topics VALUES(2,'/second','sensor_msgs/msg/Imu','cdr');
                   INSERT INTO messages SELECT id+3,2,timestamp+5000000,data FROM messages WHERE topic_id=1;""")
        t = audit([self.a])["timelines"]
        self.assertEqual(t["record"]["common_span_ms"], 15)
        self.assertEqual(t["header"]["common_span_ms"], 20)
        self.assertEqual(sum(t["record"]["tracks"][1]["counts"]), 3)

    def test_redacted_html(self):
        self.query("UPDATE topics SET name='<script>alert(1)</script>'")
        report = html_report(audit([self.a]))
        self.assertNotIn("alert", report)
        self.assertNotIn(self.a.name, report)
        self.assertIn("<svg", report)
        named = html_report(audit([self.a], names=True))
        self.assertNotIn("<script>", named)
        self.assertIn("&lt;script&gt;", named)

    def test_cli_outputs(self):
        html, js = self.root / "a.html", self.root / "a.json"
        args = [str(self.a), "--html", str(html), "--out", str(js)]
        self.assertEqual(main(args), 0)
        self.assertEqual(json.loads(js.read_text())["format_version"], 2)
        self.assertIn("Recording health", html.read_text(encoding="utf-8"))
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(main(args), 2)

    def test_empty_or_invalid(self):
        self.query("DELETE FROM messages")
        with self.assertRaises(ValueError):
            audit([self.a])
        self.assertTrue(audit([self.a, self.b])["warnings"])
        self.query("INSERT INTO messages VALUES(1,9,123,x'00')")
        with self.assertRaises(ValueError):
            audit([self.a])

    def test_corrupt_inputs(self):
        for ext in ("db3", "mcap", "other"):
            file = self.root / ("broken." + ext)
            file.write_bytes(b"not a recording")
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(main([str(file)]), 2)

    def test_large_payloads(self):
        self.query("""WITH RECURSIVE seq(i) AS (VALUES(1) UNION ALL SELECT i+1 FROM seq WHERE i<64)
                   INSERT INTO messages SELECT i+3,1,2000000000+i,zeroblob(1048576) FROM seq;""")
        self.assertGreater(self.a.stat().st_size, 64 * 1024**2)
        self.assertEqual(audit([self.a])["channels"][0]["record"]["samples"], 67)

    def test_many_messages(self):
        self.query("""WITH RECURSIVE seq(i) AS (VALUES(1) UNION ALL SELECT i+1 FROM seq WHERE i<100000)
                   INSERT INTO messages SELECT i+3,1,2000000000+i,x'ff' FROM seq;""")
        result = audit([self.a])
        self.assertEqual(result["channels"][0]["invalid_headers"], 100000)
        self.assertEqual(sum(result["timelines"]["record"]["tracks"][0]["counts"]), 100003)

    @unittest.skipUnless(Writer, "install mcap")
    def test_mcap_order_and_compression(self):
        for compression in (CompressionType.NONE, CompressionType.ZSTD, CompressionType.LZ4):
            with self.subTest(codec=compression):
                path = self.root / "demo.mcap"
                with path.open("wb") as stream:
                    writer = Writer(stream, compression=compression, chunk_size=128)
                    writer.start(profile="ros2")
                    schema = writer.register_schema("sensor_msgs/msg/Imu", "ros2msg", b"")
                    channel = writer.register_channel("/demo", "cdr", schema)
                    for ns in (30, 20, 20, 50):
                        data = b"\x00\x01\x00\x00" + struct.pack("<iI", 2, ns)
                        writer.add_message(channel, ns, data, ns)
                    writer.finish()
                r = audit([path])
                self.assertNotIn("/demo", json.dumps(r))
                for key in ("header", "record"):
                    row = r["channels"][0][key]
                    self.assertEqual((row["backwards"], row["repeated"]), (1, 1))
