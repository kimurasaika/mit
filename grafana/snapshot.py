"""Copy the hub's SQLite (WAL mode) to grafana/data/snapshot.db every 2 s.

Grafana runs in a Linux container; SQLite WAL over a Windows bind mount fails with
"disk I/O error", so Grafana reads this plain (rollback-journal) copy instead.
Run next to the hub:  python snapshot.py
"""
import os, sqlite3, time

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "armband-system", "hub", "data", "safedor.db")
DST = os.path.join(HERE, "data", "snapshot.db")
os.makedirs(os.path.dirname(DST), exist_ok=True)
while True:
    try:
        src = sqlite3.connect(f"file:{SRC}?mode=ro", uri=True)
        dst = sqlite3.connect(DST)
        src.backup(dst)
        dst.execute("PRAGMA journal_mode=DELETE")
        dst.close(); src.close()
    except sqlite3.Error as e:
        print("snapshot:", e)
    time.sleep(2)
