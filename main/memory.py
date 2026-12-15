"""Robot memory: SQLite database of runs, events and per-bottle state (survives restarts)."""
import json
import sqlite3
import threading
import time
from pathlib import Path

SCHEMA = """
CREATE TABLE IF NOT EXISTS runs(id INTEGER PRIMARY KEY AUTOINCREMENT, started REAL, ended REAL, mode TEXT, result TEXT);
CREATE TABLE IF NOT EXISTS events(id INTEGER PRIMARY KEY AUTOINCREMENT, ts REAL, run_id INTEGER, level TEXT, kind TEXT, data TEXT);
CREATE TABLE IF NOT EXISTS bottles(run_id INTEGER, number INTEGER, state TEXT, attempts INTEGER DEFAULT 0, picked REAL, placed REAL,
                                   PRIMARY KEY(run_id, number));
"""


class Memory:
    def __init__(self, path):
        if str(path) != ":memory:":
            Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(str(path), check_same_thread=False)
        self.lock = threading.Lock()
        with self.lock:
            self.db.executescript(SCHEMA)
        self.run_id = None

    def start_run(self, mode="auto"):
        with self.lock:
            cur = self.db.execute("INSERT INTO runs(started, mode) VALUES(?,?)", (time.time(), mode))
            self.db.commit()
            self.run_id = cur.lastrowid
        return self.run_id

    def end_run(self, result):
        with self.lock:
            if self.run_id:
                self.db.execute("UPDATE runs SET ended=?, result=? WHERE id=?", (time.time(), result, self.run_id))
                self.db.commit()

    def event(self, kind, data=None, level="info"):
        with self.lock:
            self.db.execute("INSERT INTO events(ts, run_id, level, kind, data) VALUES(?,?,?,?,?)",
                            (time.time(), self.run_id, level, kind, json.dumps(data, default=str)))
            self.db.commit()

    def set_bottle(self, number, state, attempts=None):
        if not self.run_id:
            return
        now = time.time()
        with self.lock:
            self.db.execute("INSERT OR IGNORE INTO bottles(run_id, number, state) VALUES(?,?,?)", (self.run_id, number, state))
            self.db.execute("UPDATE bottles SET state=? WHERE run_id=? AND number=?", (state, self.run_id, number))
            if attempts is not None:
                self.db.execute("UPDATE bottles SET attempts=? WHERE run_id=? AND number=?", (attempts, self.run_id, number))
            if state == "carried":
                self.db.execute("UPDATE bottles SET picked=? WHERE run_id=? AND number=?", (now, self.run_id, number))
            if state == "placed":
                self.db.execute("UPDATE bottles SET placed=? WHERE run_id=? AND number=?", (now, self.run_id, number))
            self.db.commit()

    def bottles(self):
        with self.lock:
            rows = self.db.execute("SELECT number, state, attempts FROM bottles WHERE run_id=? ORDER BY number",
                                   (self.run_id,)).fetchall()
        return [{"number": n, "state": s, "attempts": a} for n, s, a in rows]

    def recent_events(self, n=30):
        with self.lock:
            rows = self.db.execute("SELECT ts, level, kind, data FROM events ORDER BY id DESC LIMIT ?", (n,)).fetchall()
        return [{"ts": ts, "level": lv, "kind": k, "data": json.loads(d) if d else None} for ts, lv, k, d in rows]

    def history(self, n=10):
        with self.lock:
            rows = self.db.execute("SELECT id, started, ended, mode, result FROM runs ORDER BY id DESC LIMIT ?", (n,)).fetchall()
        return [dict(zip(("id", "started", "ended", "mode", "result"), r)) for r in rows]
