# tools/reagents — reagent inventory

What is on the shelf, in the fridge and in the freezer, when each container arrived and was
opened, when it runs out of date, and which solutions were made from it. Not an instrument:
it moves nothing and measures nothing.

```
python -m tools.reagents serve                 # http://127.0.0.1:8772/  (--host 0.0.0.0 for the lab network)
python -m tools.reagents serve --read-only     # a viewer that refuses edits
python -m tools.reagents import SEED.json      # load records; same seed twice adds nothing (--update rewrites)
python -m tools.reagents status                # counts, as on the SDL dashboard card
python -m tools.reagents export lots > lots.csv
```

## Data

One SQLite file, `<data root>/reagents/inventory.sqlite3` (data root as in `tools.runs.data_root`:
`config.yaml data.root` > `SDL_DATA_ROOT` > `dataset/`), gitignored with the rest of `dataset/`.

| Table | Row | Key fields |
|---|---|---|
| `items` | what a reagent is | vendor, catalog no., storage (`rt`, `fridge`, `freezer`), published shelf life unopened / after opening, its basis, quote, URL |
| `lots` | one container | ordered, received, opened, label expiry, emptied, discarded, lot no., location |
| `solutions` | a solution made in the lab | components (each may point at a lot), pH, volume, made date, use-by days |
| `sources` | evidence for a date | mail / Slack / session log / file, reference, quoted line, stated or inferred |
| `events` | append-only log | received, opened, made, emptied, discarded, edited |

## Expiry rule (`shelf.py`)

1. label date on the container, if recorded;
2. else received date + published unopened shelf life;
3. if open and an after-opening life is published, opened date + that life when earlier.

No label date and nothing published: the page shows **TBU**, never a guess. A shelf life taken
from a vendor's general policy or a secondary source prints with **≈**. "Soon" = within 30 days
(lots) or 7 days (made solutions).

## Page

Board (one card per storage place, rows per container, like the cluster monitor's host cards),
Timeline (shelf life used vs left, opened marks, today line), Log (events by month). Tap a row for
its dates, shelf-life source and evidence; mark opened, empty or discarded; record a received lot
or a made solution with **+ Record**. Polls every 10 s. Light and dark themes; phone width works.

## SDL dashboard

`ReagentsNode` (registered in `dashboard/app.py`) shows the counts as a read-only card. It has no
commands; edits go through this page.
