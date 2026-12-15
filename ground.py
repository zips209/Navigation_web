"""Estimate the indoor floor for point-cloud previews, in the cloud's own frame."""
import numpy as np


def floor_plane(points):
    """Fit z = ax + by + c to the dominant low, near-horizontal surface."""
    if len(points) < 3:
        return None
    rng = np.random.default_rng(0)
    sample = points[rng.choice(len(points), min(4096, len(points)), replace=False)]
    low = sample[sample[:, 2] <= np.median(sample[:, 2])]
    if len(low) < 3:
        return None
    best_count = 0
    best = None
    for _ in range(80):
        p, q, r = low[rng.choice(len(low), 3, replace=False)]
        nx, ny, nz = np.cross(q - p, r - p)
        if abs(nz) < 1e-8 or np.hypot(nx, ny) > 0.35 * abs(nz):
            continue
        a, b = -nx / nz, -ny / nz
        c = p[2] - a * p[0] - b * p[1]
        residual = sample[:, 2] - (a * sample[:, 0] + b * sample[:, 1] + c)
        inliers = np.abs(residual) < 0.035
        count = np.count_nonzero(inliers)
        if count > best_count and np.mean(residual < -0.07) < 0.15:
            best, best_count = sample[inliers], count
    if best_count < max(3, 0.1 * len(sample)):
        return None
    design = np.column_stack((best[:, :2], np.ones(best_count)))
    plane, _, rank, _ = np.linalg.lstsq(design, best[:, 2], rcond=None)
    return plane.tolist() if rank == 3 else None


def above_floor(points, plane):
    if plane is None or not len(points):
        return points
    a, b, c = plane
    floor_z = a * points[:, 0] + b * points[:, 1] + c
    return points[points[:, 2] >= floor_z + 0.10]
