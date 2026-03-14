#!/usr/bin/env python3
"""
VOSA Scoring Functions

Pure-function implementations of the core VOSA algorithms, directly derived
from the official VOSA repository's pick_and_place_vision.py.

These are separated from the ROS node for easy unit testing and reuse.

Reference equations from the VOSA paper (HRI 2025):
  confidence(g) = w1 * dot(u_h, u_r^g) + w2 * exp(-||p_ee - p_g||)
  alpha = f(confidence)  where f is linear/sigmoid/piecewise
  u_blend = alpha * u_r + (1 - alpha) * u_h
"""

import math
import numpy as np
from typing import List, Tuple, Optional


def compute_direction_to_goal(ee_position: np.ndarray,
                               goal_position: np.ndarray) -> np.ndarray:
    """Compute unit direction vector from end-effector to goal.

    Reference: VOSA compute_ur_for_all_goals()

    Args:
        ee_position: [x, y, z] of end-effector
        goal_position: [x, y, z] of goal/object

    Returns:
        Unit direction vector [x, y, z], or zero vector if too close
    """
    direction = goal_position - ee_position
    dist = np.linalg.norm(direction)
    if dist <= 0.02:  # Same threshold as VOSA reference
        return np.zeros(3)
    return direction / dist


def compute_confidence(human_input: np.ndarray,
                       robot_direction: np.ndarray,
                       distance_to_goal: float,
                       w1: float = 0.3,
                       w2: float = 0.7,
                       confidence_min: float = 0.0,
                       confidence_max: float = 1.0) -> float:
    """Compute VOSA confidence score for a single goal.

    Faithful implementation of VOSA pick_and_place_vision.py compute_confidence().

    Formula: confidence = w1 * dot(u_h, u_r[0:3]) + w2 * exp(-dist)

    Args:
        human_input: Normalized human joystick direction [x, y, z]
        robot_direction: Unit direction from EE to goal [x, y, z]
        distance_to_goal: Euclidean distance from EE to goal (meters)
        w1: Weight for directional agreement term (default: 0.3)
        w2: Weight for distance proximity term (default: 0.7)
        confidence_min: Minimum confidence (default: 0.0)
        confidence_max: Maximum confidence (default: 1.0)

    Returns:
        Confidence score in [confidence_min, confidence_max]
    """
    # Term 1: Directional agreement — dot product of human input and robot direction
    term1 = w1 * np.dot(human_input[:3], robot_direction[:3])

    # Term 2: Distance proximity — exponential decay with distance
    term2 = w2 * math.exp(-distance_to_goal)

    confidence = term1 + term2
    return max(min(confidence, confidence_max), confidence_min)


def compute_alpha(confidence: float,
                  method: str = 'piecewise',
                  alpha_min: float = 0.0,
                  alpha_max: float = 0.8) -> float:
    """Map confidence to autonomy level (alpha).

    Faithful implementation of VOSA pick_and_place_vision.py compute_alpha().

    Args:
        confidence: Confidence score [0.0, 1.0]
        method: 'linear', 'sigmoid', or 'piecewise'
        alpha_min: Minimum alpha value
        alpha_max: Maximum alpha value

    Returns:
        Alpha value in [alpha_min, alpha_max]
    """
    if method == 'linear':
        alpha = alpha_min + (alpha_max - alpha_min) * confidence

    elif method == 'sigmoid':
        k = 10  # Steepness of the curve
        alpha = alpha_min + (alpha_max - alpha_min) / (1 + math.exp(-k * (confidence - 0.5)))

    elif method == 'piecewise':
        if confidence < 0.4:
            alpha = alpha_min
        elif 0.4 <= confidence < 0.7:
            # Linear interpolation between alpha_min and alpha_max
            theta = (alpha_max - alpha_min) / 0.3
            offset = alpha_min - (theta * 0.4)
            alpha = theta * confidence + offset
        else:
            alpha = alpha_max
    else:
        raise ValueError(f"Unknown alpha method: {method}")

    return max(min(alpha, alpha_max), alpha_min)


def infer_goal(confidences: List[float]) -> Tuple[int, float]:
    """Infer the most likely goal using softmax over confidences.

    Faithful implementation of VOSA pick_and_place_vision.py infer_goal().

    Args:
        confidences: List of raw confidence scores for each goal

    Returns:
        Tuple of (inferred_goal_index, inferred_confidence)
    """
    if not confidences:
        return -1, 0.0

    # Softmax normalization
    confidences_arr = np.array(confidences)
    # Numerical stability: subtract max
    exp_conf = np.exp(confidences_arr - np.max(confidences_arr))
    softmax_conf = exp_conf / np.sum(exp_conf)

    inferred_index = int(np.argmax(softmax_conf))
    inferred_confidence = float(softmax_conf[inferred_index])

    return inferred_index, inferred_confidence


def ema_smooth(current_value: float,
               previous_value: float,
               tau: float = 0.3) -> float:
    """Exponential moving average smoothing.

    Args:
        current_value: New raw value
        previous_value: Previous smoothed value
        tau: Smoothing factor (0 = no update, 1 = no smoothing)

    Returns:
        Smoothed value
    """
    return (1.0 - tau) * previous_value + tau * current_value


def cosine_similarity_2d(vec_a: np.ndarray, vec_b: np.ndarray) -> float:
    """Compute cosine similarity between two vectors (XY plane).

    Args:
        vec_a: First vector (at least 2D)
        vec_b: Second vector (at least 2D)

    Returns:
        Cosine similarity in [-1.0, 1.0]
    """
    a_xy = vec_a[:2]
    b_xy = vec_b[:2]
    norm_a = np.linalg.norm(a_xy)
    norm_b = np.linalg.norm(b_xy)

    if norm_a < 1e-9 or norm_b < 1e-9:
        return 0.0

    return float(np.dot(a_xy, b_xy) / (norm_a * norm_b))
