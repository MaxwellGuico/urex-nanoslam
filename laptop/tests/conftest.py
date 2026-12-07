"""Put the laptop tool folders on sys.path so tests import them by module name."""
import sys
from pathlib import Path

LAPTOP = Path(__file__).resolve().parents[1]
for sub in ('', 'common', 'mapping', 'localisation'):
    path = str(LAPTOP / sub)
    if path not in sys.path:
        sys.path.insert(0, path)
