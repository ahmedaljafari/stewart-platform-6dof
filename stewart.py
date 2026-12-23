"""Inverse kinematics for the 6-DOF Stewart platform in this repository.

Usage:
    python stewart.py                          # rest position
    python stewart.py --z 30                   # lift 30 mm
    python stewart.py --z 12 --roll 3 --pitch -4

Lengths are in millimetres and angles in degrees.
"""
import argparse

import numpy as np

# Lower joints on the base, and upper joints measured from the platform centre.
BASE = np.array([[286.4, -194.5, 87], [25.2, 345.2, 87], [-311.6, -150.8, 87],
                 [194.5, -286.4, 87], [150.8, 311.6, 87], [-345.2, -25.2, 87]])
PLATFORM = np.array([[235.1, 11.2, 0], [-127.3, 198.0, 0], [-107.8, -209.2, 0],
                     [-11.2, -235.1, 0], [209.2, 107.8, 0], [-198.0, 127.3, 0]])
HOME = np.array([0.0, 0.0, 567.0])

MAX_STROKE = 58.0  # each leg, longer or shorter than at rest
AXIS_LIMITS = np.array([80.0, 80.0, 58.0, 12.0, 12.0, 12.0])  # x, y, z, roll, pitch, yaw


def rotation(roll, pitch, yaw):
    """Rotation matrix Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    r, p, y = np.radians([roll, pitch, yaw])
    rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def leg_lengths(position, angles):
    """Joint-to-joint length of each leg: L = |p + R a - b|."""
    tops = HOME + np.asarray(position, float) + PLATFORM @ rotation(*angles).T
    return np.linalg.norm(tops - BASE, axis=1)


def strokes(position, angles):
    """How far each leg extends (+) or shortens (-) from rest."""
    return leg_lengths(position, angles) - leg_lengths([0, 0, 0], [0, 0, 0])


def shared_travel(position, angles):
    """Fraction of the shared travel in use. The design allows at most 1."""
    pose = np.concatenate([np.asarray(position, float), np.asarray(angles, float)])
    return float(np.sum(np.abs(pose) / AXIS_LIMITS))


def within_limits(position, angles):
    """Check stroke and shared travel only, not collisions or joint angles."""
    return (shared_travel(position, angles) <= 1 + 1e-9
            and bool(np.all(np.abs(strokes(position, angles)) <= MAX_STROKE)))


def main():
    parser = argparse.ArgumentParser(description="Leg strokes for a platform pose.")
    for name in ("x", "y", "z", "roll", "pitch", "yaw"):
        parser.add_argument(f"--{name}", type=float, default=0.0)
    a = parser.parse_args()
    position, angles = [a.x, a.y, a.z], [a.roll, a.pitch, a.yaw]
    for i, s in enumerate(strokes(position, angles), 1):
        print(f"Leg {i}: {s:+6.1f} mm")
    print(f"Shared travel: {shared_travel(position, angles):.0%}")
    print("Within stroke and travel limits" if within_limits(position, angles)
          else "OUTSIDE the limits")


if __name__ == "__main__":
    main()
