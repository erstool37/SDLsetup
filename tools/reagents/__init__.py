"""Reagent inventory: purchased lots, user-made solutions, shelf life, and their evidence.

Not an instrument: it measures nothing and moves nothing. It sits in ``tools/``
because it *reports* (what is in the fridge, what runs out of date) and a run
script may read it (which lot went into a plate). The page is served by
``python -m tools.reagents serve``; the SDL dashboard shows a summary card
through :class:`tools.reagents.node.ReagentsNode`.
"""
from .api import *  # noqa: F401,F403
from .api import __all__  # noqa: F401
