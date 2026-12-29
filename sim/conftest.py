"""The tests were written for the Rev D cell (its numbers, its stations, the tracked plans), so they build it
unless LAYOUT is set. The default layout of the scripts is Rev E (g2_model.LAYOUT)."""
import os

os.environ.setdefault("LAYOUT", "revD")
