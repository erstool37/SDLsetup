#!/usr/bin/env python3
"""Reagent inventory: serve the page, import a seed, print a summary, or export CSV.

    python -m tools.reagents serve [--port 8772] [--host 127.0.0.1] [--read-only]
    python -m tools.reagents import SEED.json [--update]
    python -m tools.reagents status
    python -m tools.reagents export lots|solutions > out.csv

--db PATH picks another SQLite file (default <data root>/reagents/inventory.sqlite3).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tools.reagents import api  # noqa: E402


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--db", default=None, help="SQLite file")
    p.add_argument("--config", default=None, help="config.yaml (default: repo root)")
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("serve", help="serve the page")
    s.add_argument("--host", default="127.0.0.1")
    s.add_argument("--port", type=int, default=8772)
    s.add_argument("--read-only", action="store_true", help="refuse every edit")
    i = sub.add_parser("import", help="import a seed JSON")
    i.add_argument("seed")
    i.add_argument("--update", action="store_true",
                   help="rewrite rows whose seed_key is already in the store")
    sub.add_parser("status", help="print counts")
    e = sub.add_parser("export", help="CSV to stdout")
    e.add_argument("what", choices=("lots", "solutions"))
    return p


def run(args: argparse.Namespace) -> int:
    inv = api.open_inventory(args.db, args.config)
    if args.cmd == "serve":
        from tools.reagents.server import serve
        serve(inv, host=args.host, port=args.port, read_only=args.read_only)
    elif args.cmd == "import":
        seed = json.loads(Path(args.seed).read_text(encoding="utf-8"))
        print(json.dumps(inv.import_seed(seed, update=args.update)))
    elif args.cmd == "status":
        print(json.dumps(inv.summary(), indent=1))
    elif args.cmd == "export":
        from tools.reagents.server import export_csv
        sys.stdout.write(export_csv(inv, args.what))
    return 0


def main(argv: list[str] | None = None) -> int:
    return run(build_parser().parse_args(argv))


if __name__ == "__main__":
    raise SystemExit(main())
