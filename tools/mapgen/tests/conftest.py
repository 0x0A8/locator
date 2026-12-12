import os
import sys

# Make `lmap` and `mapgen` importable when pytest runs from any directory
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
