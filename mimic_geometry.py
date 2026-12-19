"""Geometry gating constants used by mimic (consistent with action pipeline features.py).

These constants live in features.py in the action pipeline repository; mimic only needs these two values.
Keep them in a small module to avoid importing the entire action feature class hierarchy. Synchronize changes to the action pipeline's gating here.
"""

FRAME_EDGE_MARGIN = 0.02      # Normalized coordinates outside the ±2% margin are considered out of frame (RTMPose extrapolation)
MIN_SEGMENT_RATIO = 0.01      # Minimum segment length for angle calculations = 1% of the image diagonal
