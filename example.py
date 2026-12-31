"""Generate a small synthetic database in a new file, never a live recording."""
import sqlite3
import struct
import sys
from pathlib import Path


def create(path, ticks=(0, 10, 20, 20, 19, 80)):
    path = Path(path)
    path.touch(exist_ok=False)
    conn = sqlite3.connect(path)
    try:
        conn.executescript("""
        CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT,
                            serialization_format TEXT);
        CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER,
                              timestamp INTEGER, data BLOB);
        INSERT INTO topics VALUES(1, '/demo/imu', 'sensor_msgs/msg/Imu', 'cdr');
        """)
        for tick in ticks:
            ns = 10**9 + tick * 10**6
            prefix = b"\x00\x01\x00\x00" + struct.pack("<iI", *divmod(ns, 10**9))
            conn.execute("INSERT INTO messages VALUES(NULL,1,?,?)", (ns + 5000, prefix))
        conn.commit()
    finally:
        conn.close()


if __name__ == "__main__":
    create(sys.argv[1] if len(sys.argv) > 1 else "demo.db3")
