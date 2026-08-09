"""Perception: turn raw per-camera detections into 3D tracks.

M0 uses ground-truth-free geometry only (triangulation + constant-velocity
Kalman tracking). A learned YOLO detector + wingbeat classifier replace the
detection front-end in M3; this tracking core stays.
"""
