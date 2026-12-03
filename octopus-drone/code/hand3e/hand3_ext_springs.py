"""Shim so the test harness (glob hand3_ext*.py) reads the spring curves of hand3_springs.py."""
from hand3_springs import spring_table, pick_ring  # noqa: F401
