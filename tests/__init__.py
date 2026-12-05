"""Offline unit tests for mavic_finder (stdlib unittest, also pytest-compatible).

Run from the repository root:
    python3 -m unittest discover -s tests -v
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = str(ROOT / "src")
if SRC not in sys.path:
    sys.path.insert(0, SRC)
