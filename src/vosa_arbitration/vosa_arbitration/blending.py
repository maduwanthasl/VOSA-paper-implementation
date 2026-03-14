#!/usr/bin/env python3
"""
VOSA Blending Functions

Pure-function implementations of the VOSA blended control computation,
derived from pick_and_place_vision.py blend_inputs().

Formula: u_blended = alpha * u_r + (1 - alpha) * u_h

Where:
    u_h = human joystick velocity (normalized)
    u_r = robot's desired velocity toward inferred goal
    alpha = autonomy level from intent scoring
"""

import numpy as np
from typing import Tuple


def blend_inputs(human_velocity: np.ndarray,
                 robot_direction: np.ndarray,
                 alpha: float,
                 speed_scale: float = 0.5,
                 max_linear: float = 0.30,
                 max_angular: float = 1.0) -> Tuple[np.ndarray, float]:
    """Compute blended velocity command.

    Faithful to VOSA blend_inputs(): u_blend = alpha * u_r + (1 - alpha) * u_h

    Args:
        human_velocity: Human joystick input [vx, vy, vz] (normalized)
        robot_direction: Robot desired direction [vx, vy, vz] (unit vector)
        alpha: Autonomy level [0.0, 1.0]
        speed_scale: Overall speed scaling factor (VOSA uses 0.5)
        max_linear: Maximum linear velocity (m/s)
        max_angular: Maximum angular velocity (rad/s)

    Returns:
        Tuple of (blended_velocity [vx, vy, vz], actual_alpha)
    """
    # Pad to 6D if needed (linear + angular)
    u_h = np.zeros(6)
    u_h[:len(human_velocity)] = human_velocity

    u_r = np.zeros(6)
    u_r[:len(robot_direction)] = robot_direction

    # Core VOSA blending formula
    blended = alpha * u_r + (1.0 - alpha) * u_h

    # Normalize linear component if magnitude > 1 (VOSA safety check)
    lin_mag = np.linalg.norm(blended[:3])
    if lin_mag > 1.0:
        blended[:3] /= lin_mag

    # Apply speed scale (VOSA uses 0.5)
    blended *= speed_scale

    # Safety clamps
    lin_speed = np.linalg.norm(blended[:3])
    if lin_speed > max_linear:
        blended[:3] *= max_linear / lin_speed

    ang_speed = np.linalg.norm(blended[3:6])
    if ang_speed > max_angular:
        blended[3:6] *= max_angular / ang_speed

    return blended, alpha


def compute_input_magnitude(human_velocity: np.ndarray) -> float:
    """Compute magnitude of human input for experiment logging.

    Reference: VOSA input_magnitude()

    Args:
        human_velocity: Human joystick input vector

    Returns:
        L2 norm magnitude
    """
    return float(np.linalg.norm(human_velocity))
