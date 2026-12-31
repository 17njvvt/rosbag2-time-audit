import hashlib
import json
from pathlib import Path
import sqlite3
import struct
import tempfile
import unittest

from bag_audit import audit, stamp, summarize
from example import create


class AuditTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "私有 hidden-label-42.db3"
        create(self.path)

    def test_read_only_and_redaction(self):
        before = hashlib.sha256(self.path.read_bytes()).digest()
        report = audit([self.path])
        self.assertEqual(before, hashlib.sha256(self.path.read_bytes()).digest())
        self.assertEqual(list(self.path.parent.iterdir()), [self.path])
        for word in ("hidden-label-42", "/demo/", "sensor_msgs", self.path.parent.name):
            self.assertNotIn(word, json.dumps(report, ensure_ascii=False))
        self.assertEqual(audit([self.path], True)["channels"][0]["topic"], "/demo/imu")

    def test_anomalies(self):
        row = audit([self.path])["channels"][0]
        self.assertEqual(row["record"], row["header"])
        for field in ("repeated", "backwards", "long_gaps"):
            self.assertEqual(row["record"][field], 1)
        self.assertIsNone(row["record"]["rate_hz"])

    def test_split_order(self):
        second = self.path.with_name("early.db3")
        create(second, (-20, -10))
        self.assertEqual(audit([second, self.path])["channels"][0]["record"]["backwards"], 1)
        self.assertEqual(audit([self.path, second])["channels"][0]["record"]["backwards"], 2)

    def test_cdr(self):
        for enc, flag in [("<", 1), (">", 0)]:
            self.assertEqual(stamp(bytes([0, flag, 0, 0]) + struct.pack(enc + "iI", 3, 4)),
                             3000000004)
        self.assertIsNone(stamp(b"short"))
        self.assertIsNone(stamp(bytes(8) + struct.pack(">I", 10**9)))

    def test_bad_message(self):
        db = sqlite3.connect(self.path)
        db.execute("UPDATE messages SET data = x'00' WHERE id=1")
        db.commit()
        db.close()
        row = audit([self.path])["channels"][0]
        self.assertEqual(row["invalid_headers"], 1)
        self.assertEqual(row["header"]["samples"], 5)

    def test_empty_and_constant(self):
        for seq in ([], [1], [1, 1]):
            self.assertIsNone(summarize(seq)["positive_p95_ms"])
        self.assertEqual(summarize([0, 10000000, 20000000])["rate_hz"], 100)

    def test_input_validation(self):
        for parts in ([], [self.path, self.path]):
            with self.assertRaises(ValueError):
                audit(parts)
        for k in (1, -5, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                audit([self.path], factor=k)
