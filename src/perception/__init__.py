"""Perception chain for the world model (design plan section 18; rows M472-M485, M549).

Modules: detector.py (PERCEPTION STAND-IN: the fake object detector, the only module that may read object truth),
locator.py (image box -> 3-D position on a known surface; real code, kept when the real detector arrives),
fusion.py (per-object estimates and uncertainty; "moved" logic; held and released objects).
"""
