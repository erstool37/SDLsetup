"""Public surface of the reagent inventory (rule 2026-08-13: callable from outside = here)."""
from __future__ import annotations

from pathlib import Path

from .shelf import SOON_DAYS, SOON_DAYS_SOLUTION, lot_view, parse_date, solution_view
from .store import CATEGORIES, STORAGE, Inventory


def default_db_path(config=None) -> Path:
    """``<data root>/reagents/inventory.sqlite3`` (data root as in :func:`tools.runs.data_root`)."""
    from tools.runs import data_root
    return data_root(config) / "reagents" / "inventory.sqlite3"


def open_inventory(path=None, config=None) -> Inventory:
    return Inventory(path or default_db_path(config))


__all__ = ["Inventory", "STORAGE", "CATEGORIES", "SOON_DAYS", "SOON_DAYS_SOLUTION",
           "lot_view", "solution_view", "parse_date", "default_db_path", "open_inventory"]
