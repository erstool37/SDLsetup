"""SDL dashboard adapter: one read-only status card for the reagent inventory."""
from __future__ import annotations

from ..node import Node
from . import api


class ReagentsNode(Node):
    kind = "inventory"

    def __init__(self, name: str = "reagents", path=None, config=None) -> None:
        super().__init__(name)
        self._path = path
        self._config = config

    def status(self) -> dict:
        try:
            path = self._path or api.default_db_path(self._config)
            if not path.exists():
                self.state = "offline"
                return self.base_status(summary="Reagent inventory (no database yet)",
                                        db=str(path))
            inv = api.Inventory(path)
            try:
                s = inv.summary()
            finally:
                inv.close()
        except Exception as exc:                                       # noqa: BLE001
            self.state = "error"
            return self.base_status(summary="Reagent inventory", error=str(exc))
        self.state = "online"
        return self.base_status(summary="Reagent inventory", db=str(path), **s)

    def command(self, name: str, **kwargs) -> dict:
        """No commands here (edits go through the reagent page); say so instead of raising."""
        return {"ok": False, "error": "reagents has no dashboard command %r; use the reagent "
                                      "page (python -m tools.reagents serve)" % name}
