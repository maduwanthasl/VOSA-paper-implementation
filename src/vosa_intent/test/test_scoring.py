#!/usr/bin/env python3
"""
Unit tests for vosa_intent.scoring — the core VOSA algorithm.

Validates:
    - Confidence formula: w1*dot(u_h, u_r) + w2*exp(-dist)
    - Alpha mapping: piecewise linear
    - Goal inference: softmax argmax
    - EMA smoothing
    - Edge cases (zero vectors, empty lists)
"""

import math
import pytest
import numpy as np

# Import the pure functions under test
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from vosa_intent.scoring import (
    compute_confidence,
    compute_direction_to_goal,
    compute_alpha,
    infer_goal,
    ema_smooth,
    cosine_similarity_2d,
)


class TestComputeConfidence:
    """Tests for compute_confidence(human_input, robot_direction, distance, w1, w2).

    Signature: compute_confidence(human_input, robot_direction, distance_to_goal,
                                   w1=0.3, w2=0.7, confidence_min=0.0, confidence_max=1.0)
    Formula: confidence = w1 * dot(u_h, u_r) + w2 * exp(-dist)
    """

    def test_moving_towards_goal(self):
        """High confidence when moving directly towards the goal."""
        ee = np.array([0.0, 0.0, 0.0])
        goal = np.array([1.0, 0.0, 0.0])
        joy_dir = np.array([1.0, 0.0, 0.0])  # Moving towards goal
        robot_dir = compute_direction_to_goal(ee, goal)
        dist = np.linalg.norm(goal - ee)
        conf = compute_confidence(joy_dir, robot_dir, dist, w1=0.3, w2=0.7)
        # w1*1.0 + w2*exp(-1.0) = 0.3 + 0.7*0.368 = 0.558
        assert conf > 0.5, f'Expected high confidence, got {conf}'

    def test_moving_away_from_goal(self):
        """Low confidence when moving away from the goal."""
        ee = np.array([0.0, 0.0, 0.0])
        goal = np.array([1.0, 0.0, 0.0])
        joy_dir = np.array([-1.0, 0.0, 0.0])  # Moving away
        robot_dir = compute_direction_to_goal(ee, goal)
        dist = np.linalg.norm(goal - ee)
        conf = compute_confidence(joy_dir, robot_dir, dist, w1=0.3, w2=0.7)
        # w1*(-1.0) + w2*exp(-1.0) = -0.3 + 0.258 → clamped to 0.0
        assert conf <= 0.1, f'Expected low confidence, got {conf}'

    def test_very_close_goal(self):
        """High confidence for nearby goal (exp term dominates)."""
        joy_dir = np.array([0.0, 1.0, 0.0])  # Perpendicular motion
        robot_dir = np.array([1.0, 0.0, 0.0])
        dist = 0.01  # Very close
        conf = compute_confidence(joy_dir, robot_dir, dist, w1=0.3, w2=0.7)
        # w1*0 + w2*exp(-0.01) ≈ 0.7*0.99 = 0.693
        assert conf > 0.6, f'Expected high confidence for nearby goal, got {conf}'

    def test_far_goal(self):
        """Low proximity contribution for far goal."""
        joy_dir = np.array([1.0, 0.0, 0.0])
        robot_dir = np.array([1.0, 0.0, 0.0])
        dist = 5.0
        conf = compute_confidence(joy_dir, robot_dir, dist, w1=0.3, w2=0.7)
        # w1*1.0 + w2*exp(-5.0) = 0.3 + 0.7*0.0067 ≈ 0.305
        assert conf < 0.4

    def test_zero_joystick(self):
        """No joystick input → confidence should still reflect proximity."""
        joy_dir = np.array([0.0, 0.0, 0.0])
        robot_dir = np.array([1.0, 0.0, 0.0])
        dist = 0.1
        conf = compute_confidence(joy_dir, robot_dir, dist, w1=0.3, w2=0.7)
        # w1*0 + w2*exp(-0.1) ≈ 0.7 * 0.905 = 0.633
        expected = 0.7 * math.exp(-0.1)
        assert abs(conf - expected) < 0.01

    def test_default_weights(self):
        """VOSA default weights w1=0.3, w2=0.7."""
        joy_dir = np.array([1.0, 0.0, 0.0])
        robot_dir = np.array([1.0, 0.0, 0.0])
        conf = compute_confidence(joy_dir, robot_dir, 1.0)  # defaults
        assert 0.0 <= conf <= 1.0


class TestComputeAlpha:
    """Tests for compute_alpha(confidence, method, alpha_min, alpha_max).

    Piecewise method has hardcoded thresholds: 0.4 and 0.7.
    """

    def test_below_low_threshold(self):
        """Confidence below 0.4 → alpha_min."""
        alpha = compute_alpha(0.2, method='piecewise', alpha_min=0.0, alpha_max=0.8)
        assert alpha == 0.0

    def test_above_high_threshold(self):
        """Confidence above 0.7 → alpha_max."""
        alpha = compute_alpha(0.9, method='piecewise', alpha_min=0.0, alpha_max=0.8)
        assert alpha == 0.8

    def test_midpoint(self):
        """Confidence at midpoint 0.55 → linear interpolation."""
        alpha = compute_alpha(0.55, method='piecewise', alpha_min=0.0, alpha_max=0.8)
        # (0.55 - 0.4) / (0.7 - 0.4) = 0.5 → alpha = 0.0 + 0.5 * 0.8 = 0.4
        assert abs(alpha - 0.4) < 0.01

    def test_at_low_boundary(self):
        """Exactly at 0.4 → alpha_min."""
        alpha = compute_alpha(0.4, method='piecewise', alpha_min=0.0, alpha_max=0.8)
        assert alpha == 0.0

    def test_at_high_boundary(self):
        """Exactly at 0.7 → alpha_max."""
        alpha = compute_alpha(0.7, method='piecewise', alpha_min=0.0, alpha_max=0.8)
        assert alpha == 0.8

    def test_linear_method(self):
        """Linear method: alpha = alpha_min + (alpha_max - alpha_min) * confidence."""
        alpha = compute_alpha(0.5, method='linear', alpha_min=0.0, alpha_max=1.0)
        assert abs(alpha - 0.5) < 1e-6


class TestInferGoal:
    """Tests for infer_goal(confidences) → (index, max_softmax_value).

    Signature: infer_goal(confidences: List[float]) → Tuple[int, float]
    """

    def test_single_high_confidence(self):
        """First element (highest) should be the inferred goal."""
        confidences = [0.9, 0.1, 0.2]
        idx, prob = infer_goal(confidences)
        assert idx == 0

    def test_softmax_output_range(self):
        """Returned probability must be in (0, 1]."""
        confidences = [0.5, 0.3, 0.8]
        idx, prob = infer_goal(confidences)
        assert 0.0 < prob <= 1.0

    def test_equal_confidences(self):
        """Equal confidences → equal softmax → prob ≈ 1/N."""
        confidences = [0.5, 0.5, 0.5]
        idx, prob = infer_goal(confidences)
        assert abs(prob - 1.0 / 3.0) < 1e-6

    def test_empty_input(self):
        """Empty confidences → index -1."""
        idx, prob = infer_goal([])
        assert idx == -1

    def test_single_item(self):
        """Single goal → index 0, probability 1.0."""
        idx, prob = infer_goal([0.7])
        assert idx == 0
        assert abs(prob - 1.0) < 1e-6

    def test_highest_index(self):
        """Highest confidence at index 2."""
        confidences = [0.1, 0.2, 0.9]
        idx, prob = infer_goal(confidences)
        assert idx == 2


class TestEmaSmooth:
    """Tests for ema_smooth(current_value, previous_value, tau).

    Formula: result = (1 - tau) * previous + tau * current
    """

    def test_full_update(self):
        """tau=1.0 → current value."""
        result = ema_smooth(1.0, 0.0, tau=1.0)
        assert result == 1.0

    def test_no_update(self):
        """tau=0.0 → previous value."""
        result = ema_smooth(1.0, 0.5, tau=0.0)
        assert result == 0.5

    def test_blend(self):
        """tau=0.3 → (1-0.3)*previous + 0.3*current."""
        result = ema_smooth(1.0, 0.0, tau=0.3)
        # (1-0.3)*0.0 + 0.3*1.0 = 0.3
        assert abs(result - 0.3) < 1e-6


class TestCosineSimilarity2D:
    """Tests for cosine_similarity_2d(a, b) — XY-only cosine."""

    def test_same_direction(self):
        assert cosine_similarity_2d([1, 0, 0], [1, 0, 0]) == pytest.approx(1.0)

    def test_opposite_direction(self):
        assert cosine_similarity_2d([1, 0, 0], [-1, 0, 0]) == pytest.approx(-1.0)

    def test_perpendicular(self):
        assert cosine_similarity_2d([1, 0, 0], [0, 1, 0]) == pytest.approx(0.0, abs=1e-6)

    def test_z_ignored(self):
        """Z component should not affect 2D cosine."""
        sim_no_z = cosine_similarity_2d([1, 0, 0], [1, 0, 0])
        sim_with_z = cosine_similarity_2d([1, 0, 99], [1, 0, -99])
        assert sim_no_z == pytest.approx(sim_with_z)

    def test_zero_vector(self):
        """Zero vector → 0.0 similarity."""
        assert cosine_similarity_2d([0, 0, 0], [1, 0, 0]) == pytest.approx(0.0)
