#!/usr/bin/env python3
"""
Unit tests for vosa_arbitration.blending — velocity blending.

Validates:
    - Blending formula: alpha*u_r + (1-alpha)*u_h (then scaled by speed_scale)
    - Safety clamping
    - Edge cases (alpha=0, alpha=1, zero inputs)
"""

import pytest
import numpy as np

import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from vosa_arbitration.blending import blend_inputs


class TestBlendInputs:
    """Tests for blend_inputs(human_vel, robot_dir, alpha, speed_scale, max_linear, max_angular).

    Returns Tuple[np.ndarray, float]. Default speed_scale=0.5.
    """

    def test_pure_teleop(self):
        """Alpha=0 → pure human input (scaled)."""
        u_h = np.array([0.1, 0.2, 0.0])
        u_r = np.array([0.5, 0.5, 0.5])
        result, _ = blend_inputs(u_h, u_r, alpha=0.0, speed_scale=1.0, max_linear=10.0)
        np.testing.assert_allclose(result[:3], u_h, atol=1e-6)

    def test_full_autonomy(self):
        """Alpha=1 → pure robot input (scaled)."""
        u_h = np.array([0.1, 0.2, 0.0])
        u_r = np.array([0.5, 0.5, 0.5])
        result, _ = blend_inputs(u_h, u_r, alpha=1.0, speed_scale=1.0, max_linear=10.0)
        np.testing.assert_allclose(result[:3], u_r, atol=1e-6)

    def test_half_blend(self):
        """Alpha=0.5 → equal blend (scaled)."""
        u_h = np.array([1.0, 0.0, 0.0])
        u_r = np.array([0.0, 1.0, 0.0])
        result, _ = blend_inputs(u_h, u_r, alpha=0.5, speed_scale=1.0, max_linear=10.0)
        # After blending: [0.5, 0.5, 0.0], norm=0.707 < 1.0, no normalization
        expected = np.array([0.5, 0.5, 0.0])
        np.testing.assert_allclose(result[:3], expected, atol=1e-6)

    def test_speed_scale_applied(self):
        """speed_scale should multiply the output."""
        u_h = np.array([0.2, 0.0, 0.0])
        u_r = np.array([0.2, 0.0, 0.0])
        result, _ = blend_inputs(u_h, u_r, alpha=0.5, speed_scale=0.5, max_linear=10.0)
        # blend = 0.2, after speed_scale=0.5 → 0.1
        assert abs(result[0] - 0.1) < 1e-6

    def test_linear_clamping(self):
        """Output should be clamped to max_linear."""
        u_h = np.array([1.0, 0.0, 0.0])
        u_r = np.array([1.0, 0.0, 0.0])
        result, _ = blend_inputs(u_h, u_r, alpha=0.5, speed_scale=1.0, max_linear=0.3)
        lin_speed = np.linalg.norm(result[:3])
        assert lin_speed <= 0.3 + 1e-6

    def test_angular_clamping(self):
        """Output angular should be clamped to max_angular."""
        u_h = np.array([0.0, 0.0, 0.0, 2.0, 0.0, 0.0])
        u_r = np.array([0.0, 0.0, 0.0, 2.0, 0.0, 0.0])
        result, _ = blend_inputs(u_h, u_r, alpha=0.5, speed_scale=1.0, max_angular=1.0)
        ang_speed = np.linalg.norm(result[3:])
        assert ang_speed <= 1.0 + 1e-6

    def test_zero_inputs(self):
        """Zero human + zero robot → zero output."""
        u_h = np.zeros(3)
        u_r = np.zeros(3)
        result, _ = blend_inputs(u_h, u_r, alpha=0.5)
        np.testing.assert_allclose(result, np.zeros(6))

    def test_returns_alpha(self):
        """Function should return the alpha value used."""
        _, alpha_out = blend_inputs(np.zeros(3), np.zeros(3), alpha=0.42)
        assert alpha_out == 0.42
