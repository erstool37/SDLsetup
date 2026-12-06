"""Web page and JSON API for the reagent inventory. Stdlib ``http.server`` only.

    GET  /                          the page (page.html)
    GET  /api/state                 everything the page draws (expiry computed for today)
    GET  /api/summary               counts (same as the SDL dashboard card)
    GET  /api/export.csv?what=lots|solutions
    POST /api/item/<id>             create or edit an item          body: item fields
    POST /api/lot                   receive a new lot               body: lot fields
    POST /api/lot/<id>              edit a lot                      body: lot fields
    POST /api/lot/<id>/<action>     open | empty | discard | undo-open   body: {"date"}
    POST /api/solution              record a made solution          body: solution fields
    POST /api/solution/<id>         edit a solution                 body: solution fields

The page polls /api/state every 10 s, like the cluster monitor. With
``read_only`` every POST answers 403.
"""
from __future__ import annotations

import csv
import http.server
import io
import json
import re
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from .store import Inventory

PAGE = Path(__file__).with_name("page.html")


class _Handler(http.server.BaseHTTPRequestHandler):
    inv: Inventory = None            # set by serve()
    read_only: bool = False
    server_version = "sdl-reagents/1"

    def log_message(self, *args) -> None:  # quiet
        pass

    def _send(self, body, ctype="application/json; charset=utf-8", status=200,
              extra: dict | None = None) -> None:
        if isinstance(body, (dict, list)):
            body = json.dumps(body, ensure_ascii=False).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self) -> None:
        u = urlparse(self.path)
        if u.path in ("/", "/index.html"):
            self._send(PAGE.read_text(encoding="utf-8"), "text/html; charset=utf-8")
        elif u.path == "/api/state":
            st = self.inv.state()
            st["read_only"] = self.read_only
            self._send(st)
        elif u.path == "/api/summary":
            self._send(self.inv.summary())
        elif u.path == "/api/export.csv":
            what = parse_qs(u.query).get("what", ["lots"])[0]
            self._send(export_csv(self.inv, what), "text/csv; charset=utf-8",
                       extra={"Content-Disposition":
                              'attachment; filename="reagents_%s.csv"' % what})
        else:
            self._send({"error": "not found"}, status=404)

    def do_POST(self) -> None:
        if self.read_only:
            self._send({"error": "read-only server"}, status=403)
            return
        try:
            n = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(n) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("body must be a JSON object")
            path = urlparse(self.path).path
            if m := re.fullmatch(r"/api/item/([\w.\-]+)", path):
                out = {"id": self.inv.upsert_item(m.group(1), body)}
            elif path == "/api/lot":
                out = {"id": self.inv.upsert_lot(body)}
            elif m := re.fullmatch(r"/api/lot/(\d+)", path):
                out = {"id": self.inv.upsert_lot(body, int(m.group(1)))}
            elif m := re.fullmatch(r"/api/lot/(\d+)/(open|empty|discard|undo-open)", path):
                self.inv.mark_lot(int(m.group(1)), m.group(2), body.get("date"))
                out = {"id": int(m.group(1))}
            elif path == "/api/solution":
                out = {"id": self.inv.upsert_solution(body)}
            elif m := re.fullmatch(r"/api/solution/(\d+)", path):
                out = {"id": self.inv.upsert_solution(body, int(m.group(1)))}
            else:
                self._send({"error": "not found"}, status=404)
                return
        except (ValueError, KeyError, json.JSONDecodeError) as exc:
            self._send({"error": str(exc)}, status=400)
            return
        out["version"] = self.inv.version()
        self._send(out)


def export_csv(inv: Inventory, what: str = "lots") -> str:
    """Lots or solutions as CSV, with a BOM so Excel opens Korean text correctly."""
    st = inv.state()
    items = {i["id"]: i for i in st["items"]}
    buf = io.StringIO()
    w = csv.writer(buf)
    if what == "solutions":
        w.writerow(["name", "components", "pH", "volume", "made_on", "use_by", "status",
                    "storage", "purpose", "discarded_on"])
        for s in st["solutions"]:
            comps = "; ".join("%s %s" % (c.get("conc", ""), c.get("name", ""))
                              for c in s["components"])
            w.writerow([s["name"], comps, s["ph"], s["volume"], s["made_on"], s["expiry"],
                        s["status"], s["storage"], s["purpose"], s["discarded_on"]])
    else:
        w.writerow(["item", "vendor", "catalog_no", "lot_no", "quantity", "received_on",
                    "opened_on", "expiry", "expiry_basis", "status", "storage",
                    "emptied_on", "discarded_on"])
        for lot in st["lots"]:
            it = items.get(lot["item_id"], {})
            w.writerow([it.get("name"), it.get("vendor"), it.get("catalog_no"), lot["lot_no"],
                        lot["quantity"], lot["received_on"], lot["opened_on"], lot["expiry"],
                        lot["basis"], lot["status"], it.get("storage"), lot["emptied_on"],
                        lot["discarded_on"]])
    return "﻿" + buf.getvalue()


def serve(inv: Inventory, host: str = "127.0.0.1", port: int = 8772,
          read_only: bool = False) -> None:
    handler = type("Handler", (_Handler,), {"inv": inv, "read_only": read_only})
    httpd = http.server.ThreadingHTTPServer((host, port), handler)
    print("[reagents] http://%s:%d/  db=%s%s" % (host, port, inv.path,
                                                  "  (read-only)" if read_only else ""))
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


__all__ = ["serve", "export_csv"]
