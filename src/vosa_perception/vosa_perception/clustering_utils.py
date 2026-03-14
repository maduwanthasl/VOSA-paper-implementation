#!/usr/bin/env python3
"""
Clustering utilities for VOSA perception.

Provides optional KMeans-based point cloud clustering similar to the official
VOSA repo's clustering.py, for use when raw point cloud input is preferred
over YOLO-based detection.

Reference: VOSA/hri-kinova-research/src/shared_control/real/clustering.py
"""

import numpy as np
from typing import List, Tuple, Optional


def voxel_downsample(points: np.ndarray, voxel_size: float = 0.05) -> np.ndarray:
    """Downsample points using voxel grid averaging.

    Faithful reimplementation of VOSA's down_sample_points().

    Args:
        points: Nx3 array of 3D points
        voxel_size: Side length of each voxel in meters

    Returns:
        Mx3 array of voxel centers (M <= N)
    """
    if points.size == 0:
        return np.empty((0, 3))

    # Compute voxel keys
    voxel_keys = ((points - np.min(points, axis=0)) // voxel_size).astype(int)
    unique_keys, inverse, counts = np.unique(
        voxel_keys, axis=0, return_inverse=True, return_counts=True)

    # Compute mean position per voxel
    centers = np.zeros((len(unique_keys), 3))
    for i in range(len(unique_keys)):
        mask = inverse == i
        centers[i] = np.mean(points[mask], axis=0)

    return centers


def kmeans_cluster(points: np.ndarray, k: int,
                   max_iter: int = 200, n_init: int = 5,
                   random_state: int = 0) -> Tuple[np.ndarray, np.ndarray]:
    """Run KMeans clustering and return centroids + labels.

    Faithful to VOSA's clustering approach using sklearn.

    Args:
        points: Nx3 array of 3D points
        k: Number of clusters
        max_iter: Maximum iterations
        n_init: Number of initializations
        random_state: Random seed

    Returns:
        Tuple of (centroids: kx3, labels: N)
    """
    if len(points) < k:
        return points.copy(), np.arange(len(points))

    try:
        from sklearn.cluster import KMeans
        kmeans = KMeans(
            n_clusters=k, random_state=random_state,
            n_init=n_init, max_iter=max_iter)
        kmeans.fit(points)
        return kmeans.cluster_centers_, kmeans.labels_
    except ImportError:
        # Fallback: simple random assignment
        labels = np.random.randint(0, k, len(points))
        centroids = np.array([
            np.mean(points[labels == i], axis=0)
            for i in range(k) if np.sum(labels == i) > 0
        ])
        return centroids, labels


def filter_workspace_bounds(points: np.ndarray,
                            x_lims: Tuple[float, float] = (-0.5, 1.0),
                            y_lims: Tuple[float, float] = (-0.5, 0.5),
                            z_lims: Tuple[float, float] = (-0.1, 0.6)
                            ) -> np.ndarray:
    """Filter points to workspace bounds.

    Inspired by VOSA's BoxedFilter.py workspace limits.

    Args:
        points: Nx3 array
        x_lims, y_lims, z_lims: (min, max) bounds

    Returns:
        Filtered Mx3 array
    """
    if points.size == 0:
        return points

    mask = (
        (x_lims[0] < points[:, 0]) & (points[:, 0] < x_lims[1]) &
        (y_lims[0] < points[:, 1]) & (points[:, 1] < y_lims[1]) &
        (z_lims[0] < points[:, 2]) & (points[:, 2] < z_lims[1])
    )
    return points[mask]
