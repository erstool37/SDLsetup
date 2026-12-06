"""SQLite store for the reagent inventory.

Tables (one file, ``<data root>/reagents/inventory.sqlite3``, gitignored with
the rest of ``dataset/``):

``items``      what a reagent *is*: name, vendor, catalog number, storage, and
               its published shelf life with the source (URL + quote).
``lots``       one physical container: received / opened / emptied dates,
               label expiry, lot number, location.
``solutions``  a solution made in the lab: components, pH, volume, made date,
               use-by rule.
``sources``    where each recorded date came from (mail, Slack, session log,
               file), so every date on the page can show its evidence.
``events``     the append-only log the page's Log tab shows.

Every write goes through this module and appends an event. Stdlib only.
"""
from __future__ import annotations

import datetime as _dt
import json
import sqlite3
import threading
from pathlib import Path

from . import shelf

SCHEMA = """
CREATE TABLE IF NOT EXISTS items (
    id TEXT PRIMARY KEY,
    name TEXT NOT NULL,
    category TEXT NOT NULL DEFAULT 'reagent',
    vendor TEXT, catalog_no TEXT, pack TEXT, cas TEXT,
    storage TEXT NOT NULL DEFAULT 'rt',
    storage_note TEXT,
    shelf_unopened_days INTEGER, shelf_opened_days INTEGER,
    shelf_basis TEXT, shelf_quote TEXT, shelf_url TEXT, shelf_fetched TEXT,
    notes TEXT,
    created TEXT NOT NULL, updated TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS lots (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    item_id TEXT NOT NULL REFERENCES items(id),
    lot_no TEXT, quantity TEXT,
    ordered_on TEXT, received_on TEXT, opened_on TEXT, label_expiry TEXT,
    emptied_on TEXT, discarded_on TEXT,
    location TEXT, notes TEXT, seed_key TEXT UNIQUE,
    created TEXT NOT NULL, updated TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS solutions (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    name TEXT NOT NULL,
    components TEXT NOT NULL DEFAULT '[]',
    ph REAL, volume TEXT, solvent TEXT, method TEXT, purpose TEXT,
    made_on TEXT, made_by TEXT, storage TEXT NOT NULL DEFAULT 'fridge',
    use_by_days INTEGER, use_by_basis TEXT, use_by_quote TEXT, use_by_url TEXT,
    discarded_on TEXT, notes TEXT, seed_key TEXT UNIQUE,
    created TEXT NOT NULL, updated TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS sources (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    target_kind TEXT NOT NULL, target_id TEXT NOT NULL,
    field TEXT, source_type TEXT, ref TEXT, quote TEXT, date TEXT,
    confidence TEXT
);
CREATE TABLE IF NOT EXISTS events (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    ts TEXT NOT NULL, day TEXT,
    kind TEXT NOT NULL, target_kind TEXT, target_id TEXT,
    summary TEXT, origin TEXT
);
CREATE INDEX IF NOT EXISTS lots_item ON lots(item_id);
CREATE INDEX IF NOT EXISTS sources_target ON sources(target_kind, target_id);
"""

STORAGE = ("rt", "fridge", "freezer")
CATEGORIES = ("protein", "salt", "buffer", "additive", "screen", "oil", "consumable",
              "reagent")
ITEM_FIELDS = ("name", "category", "vendor", "catalog_no", "pack", "cas", "storage",
               "storage_note", "shelf_unopened_days", "shelf_opened_days", "shelf_basis",
               "shelf_quote", "shelf_url", "shelf_fetched", "notes")
LOT_FIELDS = ("item_id", "lot_no", "quantity", "ordered_on", "received_on", "opened_on",
              "label_expiry", "emptied_on", "discarded_on", "location", "notes", "seed_key")
SOLUTION_FIELDS = ("name", "components", "ph", "volume", "solvent", "method", "purpose",
                   "made_on", "made_by", "storage", "use_by_days", "use_by_basis",
                   "use_by_quote", "use_by_url", "discarded_on", "notes", "seed_key")
DATE_FIELDS = {"ordered_on", "received_on", "opened_on", "label_expiry", "emptied_on",
               "discarded_on", "made_on", "shelf_fetched"}


def _now() -> str:
    return _dt.datetime.now().astimezone().isoformat(timespec="seconds")


def _clean(fields: tuple[str, ...], data: dict) -> dict:
    """Keep known fields; normalise dates to ISO and empty strings to None."""
    out = {}
    for key in fields:
        if key not in data:
            continue
        value = data[key]
        if isinstance(value, str):
            value = value.strip() or None
        if key in DATE_FIELDS and value is not None:
            value = shelf.parse_date(value).isoformat()       # raises on garbage
        if key == "components" and not isinstance(value, str):
            value = json.dumps(value or [], ensure_ascii=False)
        if key in ("shelf_unopened_days", "shelf_opened_days", "use_by_days") \
                and value is not None:
            value = int(value)
        if key == "ph" and value is not None:
            value = float(value)
        if key == "storage" and value is not None and value not in STORAGE:
            raise ValueError("storage must be one of %s, got %r" % (STORAGE, value))
        out[key] = value
    return out


def _changed(old, fields: dict) -> dict:
    """Only the fields whose value differs from the stored row (no-op edits log nothing)."""
    return {k: v for k, v in fields.items() if old[k] != v}


class Inventory:
    """One SQLite file. Thread-safe for the small HTTP server (one lock, short writes)."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._db = sqlite3.connect(str(self.path), check_same_thread=False)
        self._db.row_factory = sqlite3.Row
        self._db.execute("PRAGMA foreign_keys = ON")
        self._db.executescript(SCHEMA)
        self._db.commit()

    # ------------------------------------------------------------ helpers
    def _rows(self, sql: str, args=()) -> list[dict]:
        return [dict(r) for r in self._db.execute(sql, args).fetchall()]

    def _event(self, kind: str, target_kind: str, target_id, summary: str,
               origin: str, day: str | None = None) -> None:
        self._db.execute(
            "INSERT INTO events(ts, day, kind, target_kind, target_id, summary, origin)"
            " VALUES (?,?,?,?,?,?,?)",
            (_now(), day, kind, target_kind, str(target_id), summary, origin))

    def version(self) -> int:
        """Bumps on every write: the page redraws only when it changes."""
        row = self._db.execute("SELECT COALESCE(MAX(id), 0) FROM events").fetchone()
        return int(row[0])

    # ------------------------------------------------------------ items
    def upsert_item(self, item_id: str, data: dict, origin: str = "ui") -> str:
        fields = _clean(ITEM_FIELDS, data)
        now = _now()
        with self._lock:
            exists = self._db.execute("SELECT * FROM items WHERE id=?", (item_id,)).fetchone()
            if exists:
                fields = _changed(exists, fields)
                if fields:
                    sets = ", ".join("%s=?" % k for k in fields)
                    self._db.execute("UPDATE items SET %s, updated=? WHERE id=?" % sets,
                                     (*fields.values(), now, item_id))
                    self._event("item-edited", "item", item_id,
                                "%s: %s" % (fields.get("name") or item_id, ", ".join(fields)),
                                origin)
            else:
                if not fields.get("name"):
                    raise ValueError("a new item needs a name")
                cols = ["id", *fields, "created", "updated"]
                self._db.execute(
                    "INSERT INTO items(%s) VALUES (%s)" % (", ".join(cols),
                                                           ", ".join("?" * len(cols))),
                    (item_id, *fields.values(), now, now))
                self._event("item-added", "item", item_id, fields["name"], origin)
            self._db.commit()
        return item_id

    # ------------------------------------------------------------ lots
    def upsert_lot(self, data: dict, lot_id: int | None = None, origin: str = "ui") -> int:
        fields = _clean(LOT_FIELDS, data)
        now = _now()
        with self._lock:
            if lot_id is None:
                if not fields.get("item_id"):
                    raise ValueError("a lot needs item_id")
                item = self._db.execute("SELECT name FROM items WHERE id=?",
                                        (fields["item_id"],)).fetchone()
                if item is None:
                    raise ValueError("unknown item %r" % fields["item_id"])
                cols = [*fields, "created", "updated"]
                cur = self._db.execute(
                    "INSERT INTO lots(%s) VALUES (%s)" % (", ".join(cols),
                                                          ", ".join("?" * len(cols))),
                    (*fields.values(), now, now))
                lot_id = int(cur.lastrowid)
                self._event("received" if fields.get("received_on") else "lot-added", "lot",
                            lot_id, "%s %s" % (item["name"], fields.get("quantity") or ""),
                            origin, fields.get("received_on"))
                for key, kind in (("opened_on", "opened"), ("emptied_on", "emptied"),
                                  ("discarded_on", "discarded")):
                    if fields.get(key):
                        self._event(kind, "lot", lot_id, item["name"], origin, fields[key])
            else:
                old = self._db.execute("SELECT * FROM lots WHERE id=?", (lot_id,)).fetchone()
                if old is None:
                    raise KeyError("no lot %s" % lot_id)
                fields = _changed(old, fields)
                if fields:
                    sets = ", ".join("%s=?" % k for k in fields)
                    self._db.execute("UPDATE lots SET %s, updated=? WHERE id=?" % sets,
                                     (*fields.values(), now, lot_id))
                    name = self._db.execute("SELECT name FROM items WHERE id=?",
                                            (old["item_id"],)).fetchone()["name"]
                    for key, kind in (("opened_on", "opened"), ("emptied_on", "emptied"),
                                      ("discarded_on", "discarded")):
                        if key in fields and fields[key] and fields[key] != old[key]:
                            self._event(kind, "lot", lot_id, name, origin, fields[key])
                    rest = [k for k in fields if k not in ("opened_on", "emptied_on",
                                                           "discarded_on")]
                    if rest:
                        self._event("lot-edited", "lot", lot_id,
                                    "%s: %s" % (name, ", ".join(rest)), origin)
            self._db.commit()
        return lot_id

    def mark_lot(self, lot_id: int, action: str, day: str | None = None,
                 origin: str = "ui") -> None:
        """open | empty | discard | reopen-undo (clears the open date)."""
        day = shelf.parse_date(day or _dt.date.today()).isoformat()
        field = {"open": "opened_on", "empty": "emptied_on", "discard": "discarded_on"}.get(action)
        if action == "undo-open":
            self.upsert_lot({"opened_on": None}, lot_id, origin)
            return
        if field is None:
            raise ValueError("unknown action %r" % action)
        self.upsert_lot({field: day}, lot_id, origin)

    # ------------------------------------------------------------ solutions
    def upsert_solution(self, data: dict, sol_id: int | None = None,
                        origin: str = "ui") -> int:
        fields = _clean(SOLUTION_FIELDS, data)
        now = _now()
        with self._lock:
            if sol_id is None:
                if not fields.get("name"):
                    raise ValueError("a solution needs a name")
                cols = [*fields, "created", "updated"]
                cur = self._db.execute(
                    "INSERT INTO solutions(%s) VALUES (%s)" % (", ".join(cols),
                                                               ", ".join("?" * len(cols))),
                    (*fields.values(), now, now))
                sol_id = int(cur.lastrowid)
                self._event("made", "solution", sol_id, fields["name"], origin,
                            fields.get("made_on"))
            else:
                old = self._db.execute("SELECT * FROM solutions WHERE id=?",
                                       (sol_id,)).fetchone()
                if old is None:
                    raise KeyError("no solution %s" % sol_id)
                fields = _changed(old, fields)
                if fields:
                    sets = ", ".join("%s=?" % k for k in fields)
                    self._db.execute("UPDATE solutions SET %s, updated=? WHERE id=?" % sets,
                                     (*fields.values(), now, sol_id))
                    if fields.get("discarded_on") and fields["discarded_on"] != old["discarded_on"]:
                        self._event("discarded", "solution", sol_id, old["name"], origin,
                                    fields["discarded_on"])
                    rest = [k for k in fields if k != "discarded_on"]
                    if rest:
                        self._event("solution-edited", "solution", sol_id,
                                    "%s: %s" % (fields.get("name") or old["name"],
                                                ", ".join(rest)), origin)
            self._db.commit()
        return sol_id

    # ------------------------------------------------------------ sources
    def add_source(self, target_kind: str, target_id, src: dict) -> None:
        with self._lock:
            self._db.execute(
                "INSERT INTO sources(target_kind, target_id, field, source_type, ref, quote,"
                " date, confidence) VALUES (?,?,?,?,?,?,?,?)",
                (target_kind, str(target_id), src.get("field"), src.get("source_type"),
                 src.get("ref"), src.get("quote"), src.get("date"), src.get("confidence")))
            self._db.commit()

    # ------------------------------------------------------------ reads
    def items(self) -> list[dict]:
        return self._rows("SELECT * FROM items ORDER BY name COLLATE NOCASE")

    def lots(self) -> list[dict]:
        return self._rows("SELECT * FROM lots ORDER BY id")

    def solutions(self) -> list[dict]:
        rows = self._rows("SELECT * FROM solutions ORDER BY made_on DESC, id DESC")
        for r in rows:
            try:
                r["components"] = json.loads(r["components"] or "[]")
            except ValueError:
                r["components"] = []
        return rows

    def sources(self) -> list[dict]:
        return self._rows("SELECT * FROM sources ORDER BY date, id")

    def events(self, n: int = 400) -> list[dict]:
        return self._rows("SELECT * FROM events ORDER BY COALESCE(day, substr(ts,1,10)) DESC,"
                          " id DESC LIMIT ?", (n,))

    def state(self, today: _dt.date | None = None) -> dict:
        """Everything the page draws, with expiry and status computed for today."""
        today = today or _dt.date.today()
        items = {i["id"]: i for i in self.items()}
        lots = self.lots()
        for lot in lots:
            lot.update(shelf.lot_view(items.get(lot["item_id"], {}), lot, today))
        sols = self.solutions()
        for s in sols:
            s.update(shelf.solution_view(s, today))
        src: dict[str, list[dict]] = {}
        for s in self.sources():
            src.setdefault("%s:%s" % (s["target_kind"], s["target_id"]), []).append(s)
        # A date whose every source is "inferred" prints with "≈" on the page.
        for kind, rows in (("lot", lots), ("solution", sols)):
            for row in rows:
                by_field: dict[str, set] = {}
                for s in src.get("%s:%s" % (kind, row["id"]), []):
                    if s.get("field"):
                        by_field.setdefault(s["field"], set()).add(s.get("confidence"))
                row["inferred"] = sorted(f for f, c in by_field.items() if c == {"inferred"})
                # an expiry counted from an inferred start date is itself approximate
                starts = ("received_on", "opened_on") if kind == "lot" else ("made_on",)
                if row.get("basis") != "label" and set(starts) & set(row["inferred"]):
                    row["approx"] = True
        return {
            "today": today.isoformat(),
            "now": _now(),
            "soon_days": shelf.SOON_DAYS,
            "soon_days_solution": shelf.SOON_DAYS_SOLUTION,
            "version": self.version(),
            "items": list(items.values()),
            "lots": lots,
            "solutions": sols,
            "sources": src,
            "events": self.events(),
        }

    def summary(self, today: _dt.date | None = None) -> dict:
        """Counts for the SDL dashboard card and the CLI."""
        st = self.state(today)
        live = [lot for lot in st["lots"] if lot["status"] != "gone"]
        sols = [s for s in st["solutions"] if s["status"] != "gone"]
        count = {k: 0 for k in ("expired", "soon", "ok", "unknown")}
        for row in live + sols:
            count[row["status"]] += 1
        return {"lots": len(live), "open": sum(1 for lot in live if lot["open"]),
                "solutions": len(sols), **count, "version": st["version"]}

    # ------------------------------------------------------------ import / export
    def import_seed(self, seed: dict, update: bool = False, origin: str = "import") -> dict:
        """Load ``{"items": [...], "lots": [...], "solutions": [...]}``.

        Items upsert by id. Lots and solutions are matched by their ``seed_key``:
        a key already in the store is skipped (``update=True`` rewrites its
        seeded fields and replaces its sources instead), so importing the same
        seed twice never duplicates a container. Each row's ``sources`` list
        goes into the sources table.
        """
        done = {"items": 0, "lots": 0, "solutions": 0, "updated": 0, "skipped": 0}
        for it in seed.get("items", []):
            self.upsert_item(it["id"], it, origin)
            with self._lock:
                self._db.execute("DELETE FROM sources WHERE target_kind='item' AND target_id=?",
                                 (it["id"],))
                self._db.commit()
            for s in it.get("sources", []):
                self.add_source("item", it["id"], s)
            done["items"] += 1
        for kind, table, rows in (("lot", "lots", seed.get("lots", [])),
                                  ("solution", "solutions", seed.get("solutions", []))):
            for row in rows:
                if kind == "solution":
                    # a component may name its source lot by that lot's seed_key
                    keys = {r["seed_key"]: r["id"] for r in self._rows(
                        "SELECT id, seed_key FROM lots WHERE seed_key IS NOT NULL")}
                    comps = []
                    for c in row.get("components") or []:
                        c = dict(c)
                        if c.get("lot") in keys and not c.get("lot_id"):
                            c["lot_id"] = keys[c.pop("lot")]
                        comps.append(c)
                    row = dict(row, components=comps)
                key = row.get("seed_key")
                old = (self._db.execute("SELECT id FROM %s WHERE seed_key=?" % table,
                                        (key,)).fetchone() if key else None)
                if old is not None and not update:
                    done["skipped"] += 1
                    continue
                target = None if old is None else int(old["id"])
                new_id = (self.upsert_lot(row, target, origin) if kind == "lot"
                          else self.upsert_solution(row, target, origin))
                if old is not None:
                    done["updated"] += 1
                    with self._lock:
                        self._db.execute("DELETE FROM sources WHERE target_kind=? AND"
                                         " target_id=?", (kind, str(new_id)))
                        self._db.commit()
                else:
                    done["lots" if kind == "lot" else "solutions"] += 1
                for s in row.get("sources", []):
                    self.add_source(kind, new_id, s)
        return done

    def close(self) -> None:
        self._db.close()


__all__ = ["Inventory", "STORAGE", "CATEGORIES"]
