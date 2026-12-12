"""numpy, imported on first use: ``from ._numpy import np`` in place of ``import numpy as np``.

WHY (io-diagnostics, 2026-10-28): numpy was the ``stock`` extra, not a runtime dependency, so every module imported without it.
Since 0.4.0 numpy always comes through robot-metrics (Zach, 2026-12-12: "revert the numpy decisions for robot metrics I am fine
making an exception here") and that guarantee is dropped; this shim stays only because every stock module imports ``np`` from it.
"""

from __future__ import annotations

MISSING = ("numpy is not installed, so the stock diagnostics cannot compute: install the stock extra "
           "(pip install 'robot-diagnostics[stock]')")


class _Numpy:
    def __getattr__(self, name: str):
        import numpy  # raises ModuleNotFoundError(name="numpy") when the extra is absent

        value = getattr(numpy, name)
        setattr(self, name, value)  # the next access is a plain attribute
        return value


def available() -> bool:
    try:
        import numpy  # noqa: F401
    except ModuleNotFoundError:
        return False
    return True


np = _Numpy()

__all__ = ["np", "available", "MISSING"]
