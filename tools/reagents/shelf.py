"""Shelf-life arithmetic: when a lot or a made solution runs out of date, and how sure we are.

Pure functions over plain dicts (rows of :mod:`tools.reagents.store`), no I/O.

Expiry of a purchased lot, first rule that applies:

1. the date printed on the label (``label_expiry``) -- authoritative;
2. else ``received_on`` + the item's published unopened shelf life;
3. if the lot is open and the item has a published after-opening life,
   ``opened_on`` + that life, when it comes earlier than 1 or 2.

Nothing published and no label date -> expiry is ``None`` and the page shows
"TBU" rather than a guess. ``basis`` says which rule won, and ``approx`` is True
unless the number is a label date or a vendor-stated figure, so the page can
prefix it with "≈".
"""
from __future__ import annotations

import datetime as _dt

#: A lot inside this many days of its expiry is "soon".
SOON_DAYS = 30
#: A made solution inside this many days of its use-by is "soon".
SOON_DAYS_SOLUTION = 7

#: Shelf-life bases, strongest first. Only the first two print without "≈".
BASES = ("label", "vendor-stated", "vendor-general-policy", "secondary-source",
         "not published")


def parse_date(value) -> _dt.date | None:
    """ISO ``YYYY-MM-DD`` (or a date) -> date; empty -> None; anything else raises."""
    if value is None or value == "":
        return None
    if isinstance(value, _dt.datetime):
        return value.date()
    if isinstance(value, _dt.date):
        return value
    return _dt.date.fromisoformat(str(value)[:10])


def _status(expiry: _dt.date | None, today: _dt.date, soon: int) -> tuple[str, int | None]:
    if expiry is None:
        return "unknown", None
    left = (expiry - today).days
    if left < 0:
        return "expired", left
    if left <= soon:
        return "soon", left
    return "ok", left


def _fraction(start: _dt.date | None, end: _dt.date | None, today: _dt.date) -> float | None:
    if start is None or end is None or end <= start:
        return None
    return max(0.0, min(1.0, (today - start).days / (end - start).days))


def lot_view(item: dict, lot: dict, today: _dt.date | None = None) -> dict:
    """Expiry, status and elapsed fraction of one purchased lot."""
    today = today or _dt.date.today()
    received = parse_date(lot.get("received_on"))
    opened = parse_date(lot.get("opened_on"))
    label = parse_date(lot.get("label_expiry"))
    item_basis = item.get("shelf_basis") or "not published"

    candidates: list[tuple[_dt.date, str, _dt.date | None]] = []   # (expiry, basis, start)
    if label is not None:
        candidates.append((label, "label", received))
    elif received is not None and item.get("shelf_unopened_days"):
        candidates.append((received + _dt.timedelta(days=int(item["shelf_unopened_days"])),
                           item_basis, received))
    if opened is not None and item.get("shelf_opened_days"):
        candidates.append((opened + _dt.timedelta(days=int(item["shelf_opened_days"])),
                           item_basis, opened))

    if candidates:
        expiry, basis, start = min(candidates, key=lambda c: c[0])
    else:
        expiry, basis, start = None, "not published", received

    gone = lot.get("emptied_on") or lot.get("discarded_on")
    if gone:
        state = "gone"
        left = (expiry - today).days if expiry else None
    else:
        state, left = _status(expiry, today, SOON_DAYS)
    return {
        "expiry": expiry.isoformat() if expiry else None,
        "basis": basis,
        "approx": basis not in ("label", "vendor-stated"),
        "status": state,
        "days_left": left,
        "fraction": _fraction(start, expiry, today),
        "open": bool(opened) and not gone,
    }


def solution_view(sol: dict, today: _dt.date | None = None) -> dict:
    """Use-by, status and elapsed fraction of one solution made in the lab."""
    today = today or _dt.date.today()
    made = parse_date(sol.get("made_on"))
    days = sol.get("use_by_days")
    use_by = made + _dt.timedelta(days=int(days)) if (made and days) else None
    basis = sol.get("use_by_basis") or "not published"
    if sol.get("discarded_on"):
        state, left = "gone", (use_by - today).days if use_by else None
    else:
        state, left = _status(use_by, today, SOON_DAYS_SOLUTION)
    return {
        "expiry": use_by.isoformat() if use_by else None,
        "basis": basis,
        "approx": basis not in ("label", "vendor-stated"),
        "status": state,
        "days_left": left,
        "fraction": _fraction(made, use_by, today),
        "age_days": (today - made).days if made else None,
    }


__all__ = ["SOON_DAYS", "SOON_DAYS_SOLUTION", "BASES", "parse_date", "lot_view",
           "solution_view"]
