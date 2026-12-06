#!/usr/bin/env python3
"""Reagent inventory: shelf-life arithmetic, idempotent seed import, HTTP round trip, dashboard card.

No hardware, no network beyond a loopback port. Uses a temporary SQLite file.

    python dev/tests/test_reagents.py
"""
from __future__ import annotations

import datetime as dt
import json
import sys
import tempfile
import threading
import urllib.request
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from tools.reagents import api, shelf  # noqa: E402
from tools.reagents.node import ReagentsNode  # noqa: E402

fails = 0


def ok(condition: bool, message: str, detail: str = "") -> None:
    global fails
    print("[test] %s: %s%s" % ("PASS" if condition else "FAIL", message,
                               "  (%s)" % detail if detail else ""))
    if not condition:
        fails += 1


T = dt.date(2026, 12, 6)
ITEM = {"shelf_unopened_days": 365, "shelf_opened_days": 90, "shelf_basis": "vendor-stated"}

# ---- shelf arithmetic
v = shelf.lot_view(ITEM, {"received_on": "2026-07-01"}, T)
ok(v["expiry"] == "2027-07-01" and v["status"] == "ok" and not v["approx"],
   "unopened lot: received + 365 d, vendor-stated prints without ≈", str(v))
v = shelf.lot_view(ITEM, {"received_on": "2026-07-01", "opened_on": "2026-11-01"}, T)
ok(v["expiry"] == "2027-01-30" and v["open"], "opened lot: opened + 90 d wins when earlier", str(v))
v = shelf.lot_view(ITEM, {"received_on": "2026-07-01", "label_expiry": "2026-12-20"}, T)
ok(v["basis"] == "label" and v["status"] == "soon" and v["days_left"] == 14,
   "label date is authoritative; 14 d left is 'soon'", str(v))
v = shelf.lot_view({}, {"received_on": "2026-07-01"}, T)
ok(v["expiry"] is None and v["status"] == "unknown", "no shelf life published -> TBU, not a guess")
v = shelf.lot_view(ITEM, {"received_on": "2025-01-01"}, T)
ok(v["status"] == "expired" and v["days_left"] < 0, "past expiry -> expired")
v = shelf.lot_view(ITEM, {"received_on": "2026-07-01", "emptied_on": "2026-11-30"}, T)
ok(v["status"] == "gone", "emptied lot is gone")
v = shelf.lot_view(dict(ITEM, shelf_basis="vendor-general-policy"), {"received_on": "2026-07-01"}, T)
ok(v["approx"], "general-policy shelf life is approximate (≈)")
s = shelf.solution_view({"made_on": "2026-12-01", "use_by_days": 7}, T)
ok(s["expiry"] == "2026-12-08" and s["status"] == "soon", "solution: made + use-by, 2 d left is soon",
   str(s))

# ---- store
with tempfile.TemporaryDirectory() as tmp:
    db = Path(tmp) / "inv.sqlite3"
    inv = api.Inventory(db)
    seed = {
        "items": [{"id": "sigma-s7653", "name": "Sodium chloride", "vendor": "Sigma",
                   "catalog_no": "S7653", "storage": "rt", "category": "salt",
                   "shelf_unopened_days": 1095, "shelf_basis": "vendor-general-policy",
                   "sources": [{"source_type": "vendor", "ref": "https://example.org"}]}],
        "lots": [{"seed_key": "nacl-1", "item_id": "sigma-s7653", "received_on": "2026-07-01",
                  "sources": [{"source_type": "file", "ref": "x.xlsx", "field": "received_on"}]}],
        "solutions": [{"seed_key": "acetate-1", "name": "0.1 M sodium acetate pH 4.6",
                       "components": [{"name": "sodium acetate", "conc": "0.1 M"}],
                       "ph": 4.6, "made_on": "2026-11-20", "use_by_days": 30}],
    }
    r1 = inv.import_seed(seed)
    r2 = inv.import_seed(seed)
    ok(r1["lots"] == 1 and r1["solutions"] == 1 and r2["skipped"] == 2,
       "importing the same seed twice adds nothing the second time", "%s %s" % (r1, r2))
    st = inv.state(T)
    ok(len(st["lots"]) == 1 and st["lots"][0]["expiry"] == "2029-06-30",
       "state computes expiry", str(st["lots"][0].get("expiry")))
    ok(len(st["sources"].get("lot:1", [])) == 1, "lot evidence stored once")
    r3 = inv.import_seed(seed, update=True)
    ok(r3["updated"] == 2 and len(inv.state(T)["sources"].get("lot:1", [])) == 1,
       "--update rewrites without duplicating evidence", str(r3))
    try:
        inv.upsert_lot({"item_id": "nope"})
        ok(False, "unknown item refused")
    except ValueError:
        ok(True, "unknown item refused")
    try:
        inv.upsert_lot({"item_id": "sigma-s7653", "received_on": "July"})
        ok(False, "garbage date refused")
    except ValueError:
        ok(True, "garbage date refused")

    # ---- HTTP round trip
    import http.server

    from tools.reagents.server import _Handler
    handler = type("H", (_Handler,), {"inv": inv, "read_only": False})
    httpd = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
    port = httpd.server_address[1]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    base = "http://127.0.0.1:%d" % port

    def post(path, body):
        req = urllib.request.Request(base + path, data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        return json.loads(urllib.request.urlopen(req, timeout=5).read())

    page = urllib.request.urlopen(base + "/", timeout=5).read().decode()
    ok("<title>SDL Reagents</title>" in page, "page served")
    ok("·" not in page, "page text has no middle dot")
    v0 = json.loads(urllib.request.urlopen(base + "/api/state", timeout=5).read())["version"]
    post("/api/lot/1/open", {"date": "2026-12-01"})
    st = json.loads(urllib.request.urlopen(base + "/api/state", timeout=5).read())
    lot = st["lots"][0]
    ok(lot["opened_on"] == "2026-12-01" and st["version"] > v0, "POST open sets date, bumps version")
    ok(any(e["kind"] == "opened" for e in st["events"]), "open logged as an event")
    new = post("/api/lot", {"item_id": "sigma-s7653", "received_on": "2026-12-06", "lot_no": "B2"})
    ok(isinstance(new.get("id"), int), "POST /api/lot creates a lot")
    csv_text = urllib.request.urlopen(base + "/api/export.csv?what=lots", timeout=5).read().decode()
    ok("Sodium chloride" in csv_text and "B2" in csv_text, "CSV export lists lots")
    httpd.shutdown()

    ro = type("R", (_Handler,), {"inv": inv, "read_only": True})
    httpd = http.server.ThreadingHTTPServer(("127.0.0.1", 0), ro)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    try:
        req = urllib.request.Request("http://127.0.0.1:%d/api/lot" % httpd.server_address[1],
                                     data=b"{}", headers={"Content-Type": "application/json"})
        urllib.request.urlopen(req, timeout=5)
        ok(False, "read-only server refuses POST")
    except urllib.error.HTTPError as exc:
        ok(exc.code == 403, "read-only server refuses POST", str(exc.code))
    httpd.shutdown()
    inv.close()

    # ---- dashboard card
    node = ReagentsNode(path=db)
    stat = node.status()
    ok(stat["state"] == "online" and stat["lots"] == 2 and stat["solutions"] == 1,
       "dashboard node reports counts", str(stat))
    missing = ReagentsNode(path=Path(tmp) / "absent.sqlite3").status()
    ok(missing["state"] == "offline", "dashboard node without a database is offline, not an error")

print("[test] ALL PASS" if fails == 0 else "[test] %d FAILED" % fails)
sys.exit(1 if fails else 0)
