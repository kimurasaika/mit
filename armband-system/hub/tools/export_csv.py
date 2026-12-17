#!/usr/bin/env python3
"""Export hub telemetry from SQLite to CSV (standard library only).

  python tools/export_csv.py                              # every device, latest run, to stdout
  python tools/export_csv.py --dev arm-02 --out arm-02.csv
  python tools/export_csv.py --db data/safedor.db --all-runs --out all.csv
  python tools/export_csv.py --events --out events.csv    # the event log instead of telemetry
  python tools/export_csv.py --runs                       # list runs (one per hub start)

Same columns as GET /api/export.csv. The raw JSON column is left out.
"""
import argparse
import csv
import os
import sqlite3
import sys
import time

HUB_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_DB = os.path.join(HUB_DIR, "data", "safedor.db")


def iso(t):
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(t / 1000.0)) if t else ""


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--db", default=DEFAULT_DB)
    p.add_argument("--dev")
    p.add_argument("--run", type=int, help="run id (default: latest)")
    p.add_argument("--all-runs", action="store_true")
    p.add_argument("--events", action="store_true", help="export events instead of telemetry")
    p.add_argument("--runs", action="store_true", help="list runs and exit")
    p.add_argument("--out", help="output file (default: stdout)")
    a = p.parse_args()
    if not os.path.isfile(a.db):
        print("no database: %s" % a.db, file=sys.stderr)
        return 2
    c = sqlite3.connect("file:%s?mode=ro" % a.db.replace("\\", "/"), uri=True)
    c.row_factory = sqlite3.Row
    if a.runs:
        for r in c.execute("SELECT run, COUNT(*) n, MIN(t) t0, MAX(t) t1, GROUP_CONCAT(DISTINCT dev) devs "
                           "FROM telemetry GROUP BY run ORDER BY run"):
            print("run %s  started %s  %6d rows  device time %s .. %s  %s"
                  % (r["run"], iso(r["run"]), r["n"], iso(r["t0"]), iso(r["t1"]), r["devs"]))
        return 0
    table = "events" if a.events else "telemetry"
    cols = [row[1] for row in c.execute("PRAGMA table_info(%s)" % table) if row[1] not in ("id", "raw")]
    where, args = [], []
    if not a.all_runs:
        run = a.run
        if run is None:
            run = c.execute("SELECT MAX(run) FROM %s" % table).fetchone()[0]
        where.append("run=?")
        args.append(run)
    if a.dev:
        where.append("dev=?")
        args.append(a.dev)
    sql = "SELECT %s FROM %s" % (",".join(cols), table)
    if where:
        sql += " WHERE " + " AND ".join(where)
    sql += " ORDER BY t, id"
    out = open(a.out, "w", newline="", encoding="utf-8") if a.out else sys.stdout
    w = csv.writer(out, lineterminator="\n")
    w.writerow(["time_iso"] + cols)
    n = 0
    for row in c.execute(sql, args):
        w.writerow([iso(row["t"])] + [row[k] for k in cols])
        n += 1
    if a.out:
        out.close()
        print("wrote %d rows to %s" % (n, a.out), file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
