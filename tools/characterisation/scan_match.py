"""2D scan matching between STATIONARY lidar clouds (point-to-line ICP).

Used as ground truth for the per-robot characterisation (rotation over N spin turns, distance
of a straight) and intended for start-pose homing. Stationary scans only: no deskew needed.

    cloud = merge_scans([LaserScan-like, ...])   # several scans taken at one pose
    res = icp(src_cloud, dst_cloud, init=(dx, dy, dth))
    res.dth, res.dx, res.dy    # pose of src frame in dst frame: p_dst = R(dth) p_src + t
    res.rms, res.inlier_frac   # quality; reject when rms is large or few inliers

Pure numpy + scipy; no ROS needed (scans are anything with ranges/angle_min/angle_increment).
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree


def scan_to_points(ranges, angle_min, angle_increment, r_min=0.15, r_max=8.0):
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > r_min) & (r < r_max)
    return np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]


def merge_scans(scans, r_min=0.15, r_max=8.0, voxel=0.01):
    """Merge scans taken at one pose; average them per ray first (less noise), then voxel-thin."""
    if not scans:
        return np.zeros((0, 2))
    n = min(len(s.ranges) for s in scans)
    R = np.array([np.asarray(s.ranges[:n], dtype=float) for s in scans])
    R[~np.isfinite(R) | (R <= r_min) | (R >= r_max)] = np.nan
    with np.errstate(all='ignore'):
        med = np.nanmedian(R, axis=0)            # per-ray median over the stationary scans
    s0 = scans[0]
    pts = scan_to_points(med, s0.angle_min, s0.angle_increment, r_min, r_max)
    if voxel > 0 and len(pts):
        key = np.floor(pts / voxel).astype(np.int64)
        _, idx = np.unique(key, axis=0, return_index=True)
        pts = pts[np.sort(idx)]
    return pts


def normals(pts, k=8):
    """Unit normals from PCA of k nearest neighbours; also a planarity score (0 = noisy, 1 = line)."""
    tree = cKDTree(pts)
    _, nn = tree.query(pts, k=min(k, len(pts)))
    nb = pts[nn]                                  # (N, k, 2)
    c = nb - nb.mean(axis=1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', c, c) / nb.shape[1]
    w, v = np.linalg.eigh(cov)                    # ascending eigenvalues
    n = v[:, :, 0]                                # smallest-eigenvalue direction = normal
    planarity = 1.0 - w[:, 0] / np.maximum(w[:, 1], 1e-12)
    return n, planarity


@dataclass
class IcpResult:
    dx: float
    dy: float
    dth: float
    rms: float            # point-to-line residual of inliers, m
    inlier_frac: float
    n_inliers: int
    iterations: int
    converged: bool


def _rot(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s], [s, c]])


def icp(src, dst, init=(0.0, 0.0, 0.0), max_iter=60, gates=(0.5, 0.25, 0.10, 0.05, 0.03), tol=1e-6):
    """Point-to-line ICP: find (dx, dy, dth) with dst ~ R(dth) src + (dx, dy).
    gates: correspondence distance gates (m), tightened as it converges."""
    if len(src) < 30 or len(dst) < 30:
        return IcpResult(*init, np.inf, 0.0, 0, 0, False)
    tree = cKDTree(dst)
    nrm, plan = normals(dst)
    good_line = plan > 0.8
    x = np.array(init, dtype=float)
    it = 0
    gi = 0
    converged = False
    for it in range(1, max_iter + 1):
        R = _rot(x[2])
        p = src @ R.T + x[:2]
        d, j = tree.query(p)
        m = (d < gates[gi]) & good_line[j]
        if m.sum() < 20:
            break
        n = nrm[j[m]]
        q = dst[j[m]]
        pm = p[m]
        # residual r = n.(p - q); d r / d(dx, dy, dth) = (nx, ny, n x (p - t) rotated part)
        ps = pm - x[:2]                                   # R src
        dpdth = np.c_[-ps[:, 1], ps[:, 0]]
        J = np.c_[n, np.einsum('ij,ij->i', n, dpdth)]
        r = np.einsum('ij,ij->i', n, pm - q)
        # Huber-like weights to limit the pull of outliers
        s = max(np.median(np.abs(r)) * 1.4826, 1e-3)
        w = 1.0 / np.maximum(1.0, np.abs(r) / (2.0 * s))
        H = J.T @ (J * w[:, None])
        g = J.T @ (w * r)
        try:
            step = -np.linalg.solve(H + 1e-9 * np.eye(3), g)
        except np.linalg.LinAlgError:
            break
        x += step
        if np.abs(step[:2]).max() < tol and abs(step[2]) < tol:
            if gi == len(gates) - 1:
                converged = True
                break
            gi += 1
        elif it % 6 == 0 and gi < len(gates) - 1:
            gi += 1
    R = _rot(x[2])
    p = src @ R.T + x[:2]
    d, j = tree.query(p)
    m = (d < gates[-1]) & good_line[j]
    r = np.einsum('ij,ij->i', nrm[j[m]], p[m] - dst[j[m]]) if m.any() else np.array([np.inf])
    return IcpResult(float(x[0]), float(x[1]), float(x[2]), float(np.sqrt(np.mean(r ** 2))),
                     float(m.mean()), int(m.sum()), it, converged)


def rotation_search(src, dst, step_deg=1.0, span_deg=30.0, gate=0.05):
    """Coarse search over rotation only (for an unknown residual angle): best fraction of src points
    landing within `gate` of dst. Returns the best angle (rad)."""
    tree = cKDTree(dst)
    best = (-1.0, 0.0)
    for a in np.deg2rad(np.arange(-span_deg, span_deg + 1e-9, step_deg)):
        d, _ = tree.query(src @ _rot(a).T)
        f = float(np.mean(d < gate))
        if f > best[0]:
            best = (f, a)
    return best[1]


def match(src, dst, init=(0.0, 0.0, 0.0), search_deg=None):
    """Robust match: optional coarse rotation search around init[2], then ICP."""
    if search_deg:
        r = _rot(init[2])
        a = rotation_search(src @ r.T, dst, span_deg=search_deg)
        init = (init[0], init[1], init[2] + a)
    return icp(src, dst, init=init)
