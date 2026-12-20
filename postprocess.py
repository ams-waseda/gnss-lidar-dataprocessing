import argparse
import time
from pathlib import Path

import gtsam
import numpy as np
import pandas as pd
import pymap3d as pm
import os
import re
import cv2
import warnings
from gtsam.symbol_shorthand import P
from scipy.interpolate import interp1d
from scipy.spatial.transform import Rotation, Slerp
from mcap.exceptions import EndOfFile
from mcap.reader import NonSeekingReader
from mcap_ros2.decoder import DecoderFactory
from plyfile import PlyData, PlyElement
from PIL import Image
from datetime import datetime
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.optimize import minimize
from scipy.spatial import cKDTree



# ---------------- Parameters ----------------
BASEPATH = Path(__file__).resolve().parent / "data"

INITIAL_YAW_DEG = 60.0

STAT_TH = 1.0                       # 1: Fix, 2: Float
ARM = np.array([0.0, 0.09, 0.18])   # lever arm (GNSS antenna - IMU), m
SIGMA_GNSS = 0.2                    # GNSS position std (m)
SIGMA_POS = 0.01                    # LiDAR odometry position std (m)
SIGMA_ATT = np.deg2rad(0.01)        # LiDAR odometry attitude std (rad)
RELATIVE_DIST_TH = 30.0             # distance threshold for loop constraints (m)
RELATIVE_TIME_TH = 5.0              # time threshold for loop constraints (s)

ORGLLH = (35.89120474, 139.57004460, 47.6648)  # base station LLH

LIDAR_HZ = 10.0                     # used for the loop-closure time gap
LEAP_SEC = 18                       # GPST - UTC seconds

# 3D pointcloud construction time window (GPST, naive)
TS_GPST = pd.Timestamp("2026-01-29 04:45:23")
TE_GPST = pd.Timestamp("2026-01-29 04:45:51")

RNG_MIN = 1.0          # short-range rejection threshold (m)
RNG_MAX = 100.0        # long-range rejection threshold (m)
INTENSITY_TH = 1       # low-intensity rejection threshold
SKIP = 1               # take every SKIP-th lidar message

LIDAR_TOPIC = "/lidar/points"

# PointCloud2 PointField layout for this bag (point_step = 23 B).
# Packed (no alignment padding); intensity is uint8, ring is uint16.
POINT_DTYPE = np.dtype(
    {
        "names":   ["x",   "y",   "z",   "intensity", "ring",  "timestamp"],
        "formats": ["<f4", "<f4", "<f4", "u1",         "<u2",   "<f8"],
        "offsets": [0,     4,     8,     12,           13,      15],
        "itemsize": 23,
    }
)

# IR application parameters

# Camera intrinsic values, standard opencv matrix form.
K = np.array([
    [808.95296262, 0.0, 365.22137067],
    [0.0, 789.09771349, 261.07802709],
    [0.0, 0.0, 1.0]
], dtype=np.float64)

# camera_q = qx qy qz qw rotation from lidar frame
q_camera = np.array([0.5, 0, 0, 0.866])
#q_camera = np.array([0.573, 0.015, -0.021, 0.819])
#q_camera = np.array([-0.620, 0.07, -0.066, 0.778])
ROT_CAM = Rotation.from_quat(q_camera)

# Intrinsic matrix of RGB camera
# NOTE: UPDATE THIS!
K_RGB = np.array([
    [4158.74720, 0.0, 1940.99516],
    [0.0, 4161.16586, 1512.04676],
    [0.0, 0.0, 1.0]
], dtype=np.float64)

# ---------------- Camera Rotation Refinement ----------------

ROTATION_MAX_DEG = 5.0

ROTATION_MAX_RANGE = 10.0
ROTATION_MIN_RANGE = 1.0

ROTATION_SAMPLE_SIZE = 30000

ROTATION_MAX_EDGE_DISTANCE = 12.0

ROTATION_GRID_X = 8
ROTATION_GRID_Y = 6

ROTATION_MIN_CELL_POINTS = 10
ROTATION_MIN_VALID_CELLS = 4

ROTATION_COVERAGE_WEIGHT = 0
ROTATION_REGULARIZATION = 0.05


# ---------------- Time helpers ----------------

def _gpst_to_unix(ts: pd.Timestamp) -> float:
    """GPST-naive Timestamp -> UTC UNIX seconds."""
    return ts.value / 1e9 - LEAP_SEC


# ---------------- Custom GTSAM factor (GPSFactorArm equivalent) ----------------

def _skew(v):
    return np.array(
        [
            [0.0, -v[2], v[1]],
            [v[2], 0.0, -v[0]],
            [-v[1], v[0], 0.0],
        ]
    )


def make_gps_factor_arm(key, measurement, arm, noise):
    """Equivalent of gtsam.GPSFactorArm (not exposed in the PyPI gtsam wheel).

    error(pose) = pose.t + pose.R @ arm - measurement
    Jacobian w.r.t. Pose3 tangent [omega; v]:
      d_err/d_omega = -R @ skew(arm)
      d_err/d_v     =  R
    """
    measurement = np.asarray(measurement, dtype=float)
    arm = np.asarray(arm, dtype=float)
    skew_arm = _skew(arm)

    def error_func(this, values, jacobians):
        pose = values.atPose3(this.keys()[0])
        R = pose.rotation().matrix()
        t = pose.translation()
        err = t + R @ arm - measurement
        if jacobians is not None:
            H = np.empty((3, 6))
            H[:, :3] = -R @ skew_arm
            H[:, 3:] = R
            jacobians[0] = H
        return err

    return gtsam.CustomFactor(noise, [key], error_func)


# ---------------- Input ----------------

def read_glim_trajectory(path):
    """Read traj_lidar.txt -> (t_gpst_unix, pos, rot).

    Columns of the file: unix_utc, x, y, z, qx, qy, qz, qw.
    The returned time is `UTC + LEAP_SEC` so that it shares a numeric scale with
    GPST-as-seconds-since-epoch derived from the GNSS file.
    """
    lio = np.loadtxt(path)
    return (
        lio[:, 0] + LEAP_SEC,
        lio[:, 1:4],
        Rotation.from_quat(lio[:, [4, 5, 6, 7]]),
    )


def read_gnss_solution(path, orgllh):
    """Read RTKLib .pos -> (t_gpst_unix, enu, stat).

    The .pos timestamps are GPST already; parsing the naive datetime and treating
    the result as seconds-since-epoch keeps the same numeric scale as the GLIM
    file once the +LEAP_SEC offset is applied there.
    """
    gps = pd.read_csv(
        path, sep=r"\s+", skiprows=26, header=None, engine="python"
    )
    dt = pd.to_datetime(
        gps[0].astype(str) + " " + gps[1].astype(str),
        format="%Y/%m/%d %H:%M:%S.%f",
    )
    # pandas 3.x defaults to datetime64[us]; force ns for an unambiguous conversion.
    t = dt.astype("datetime64[ns]").astype("int64").to_numpy() / 1e9
    lla = gps.iloc[:, 2:5].to_numpy(dtype=float)
    e, n, u = pm.geodetic2enu(lla[:, 0], lla[:, 1], lla[:, 2], *orgllh)
    return t, np.column_stack([e, n, u]), gps.iloc[:, 5].to_numpy(dtype=float)

def read_pointcloud(mcap_path: Path, skip: int = 1) -> np.ndarray:
    """Stream PointCloud2 messages on LIDAR_TOPIC into one structured ndarray.

    Uses NonSeekingReader + log_time_order=False to bypass the file summary,
    which is malformed in this particular bag. The trailing record may also be
    truncated (EndOfFile); stop gracefully when that happens.
    """
    chunks = []
    n_msgs = 0
    with open(mcap_path, "rb") as f:
        reader = NonSeekingReader(f, decoder_factories=[DecoderFactory()])
        it = reader.iter_decoded_messages(
            topics=[LIDAR_TOPIC], log_time_order=False
        )
        try:
            for idx, (_s, _c, _r, msg) in enumerate(it):
                if idx % skip != 0:
                    continue
                buf = msg.data if isinstance(
                    msg.data, (bytes, bytearray, memoryview)
                ) else bytes(msg.data)
                chunks.append(
                    np.frombuffer(
                        buf, dtype=POINT_DTYPE, count=msg.width * msg.height
                    )
                )
                n_msgs += 1
        except EndOfFile:
            pass
    print(f"  decoded {n_msgs} messages")
    return np.concatenate(chunks)


# ---------------- Trajectory Processing ----------------

def interpolate_gnss(tgps, enugps, stat_gps, tlio):
    """Linearly resample GNSS ENU position and quality flag at LiDAR timestamps."""
    enu = interp1d(
        tgps, enugps, axis=0, kind="linear",
        bounds_error=False, fill_value=np.nan,
    )(tlio)
    stat = interp1d(
        tgps, stat_gps, kind="linear",
        bounds_error=False, fill_value=np.nan,
    )(tlio)
    return enu, stat


def apply_initial_yaw(pos, rot, yaw_deg, origin):
    """Rotate by `yaw_deg` around Z and translate so it starts at `origin`.

    Equivalent to MATLAB:
        q = quaternion([0 0 yaw_deg], "eulerd", "XYZ", "frame");
        tform = rigidtform3d(q.rotmat("point"), origin);
        pos_out = transformPointsForward(tform, pos);
        rot_out = q * rot;
    """
    q = Rotation.from_euler("z", yaw_deg, degrees=True)
    return q.apply(pos) + origin, q * rot


def _pose3(rot, translation):
    return gtsam.Pose3(gtsam.Rot3(rot.as_matrix()), translation)


def build_factor_graph(qlio_trans, enugpsi, stati, qlio, poslio):
    """Build the pose graph: per-node GNSS arm factor, sequential odometry
    BetweenFactor, and one loop-closure BetweenFactor per node when a spatially
    close but temporally distant neighbour exists.

    Returns (graph, initials, loop_pairs (M, 2)).
    """
    noise_pose = gtsam.noiseModel.Diagonal.Sigmas(
        np.concatenate([SIGMA_ATT * np.ones(3), SIGMA_POS * np.ones(3)])
    )
    noise_gnss = gtsam.noiseModel.Diagonal.Sigmas(SIGMA_GNSS * np.ones(3))

    graph = gtsam.NonlinearFactorGraph()
    initials = gtsam.Values()
    time_gap_samples = RELATIVE_TIME_TH * LIDAR_HZ
    loop_pairs = []
    n = len(qlio_trans)

    for i in range(n):
        # Initial pose: yaw-aligned LiDAR attitude, GNSS-interpolated position
        initials.insert(P(i), _pose3(qlio_trans[i], enugpsi[i]))

        # GNSS factor (only at fix quality and finite interp)
        if stati[i] <= STAT_TH and np.all(np.isfinite(enugpsi[i])):
            graph.add(make_gps_factor_arm(P(i), enugpsi[i], ARM, noise_gnss))

        # Sequential between-pose factor from raw LiDAR odometry
        if i > 0:
            rel = _pose3(qlio[i - 1], poslio[i - 1]).between(
                _pose3(qlio[i], poslio[i])
            )
            graph.add(gtsam.BetweenFactorPose3(P(i - 1), P(i), rel, noise_pose))

        # Loop-closure-style relative factor between distant-in-time nodes
        dist = np.linalg.norm(poslio - poslio[i], axis=1)
        order = np.argsort(dist)
        cand = np.where(
            (dist[order] < RELATIVE_DIST_TH)
            & (np.abs(order - i) > time_gap_samples)
        )[0]
        if len(cand):
            j = int(order[cand[0]])
            rel = _pose3(qlio[i], poslio[i]).between(
                _pose3(qlio[j], poslio[j])
            )
            graph.add(gtsam.BetweenFactorPose3(P(i), P(j), rel, noise_pose))
            loop_pairs.append((i, j))

    loop_pairs = (
        np.array(loop_pairs) if loop_pairs else np.empty((0, 2), dtype=int)
    )
    return graph, initials, loop_pairs


def optimize(graph, initials):
    """Run Levenberg-Marquardt, print stats, return optimized Values."""
    params = gtsam.LevenbergMarquardtParams()
    params.setVerbosity("TERMINATION")
    optimizer = gtsam.LevenbergMarquardtOptimizer(graph, initials, params)

    print("optimization...")
    print(f"Initial Error: {optimizer.error():.2f}")
    t0 = time.perf_counter()
    results = optimizer.optimize()
    print(f"Error: {optimizer.error():.2f} Iter: {optimizer.iterations()}")
    print(f"Elapsed: {time.perf_counter() - t0:.3f} s")
    return results


def extract_estimates(results, n):
    """Pull (xyz, rpy_deg, quat_xyzw) for each P(i) from the optimized Values."""
    x = np.full((n, 3), np.nan)
    rpy = np.full((n, 3), np.nan)
    q = np.full((n, 4), np.nan)
    for i in range(n):
        pose = results.atPose3(P(i))
        x[i] = pose.translation()
        rpy[i] = np.rad2deg(pose.rotation().rpy())
        qq = pose.rotation().toQuaternion()
        # MATLAB ".coeffs()" follows the Eigen convention (x, y, z, w)
        q[i] = [qq.x(), qq.y(), qq.z(), qq.w()]
    return x, rpy, q


# ---------------- Mapping Processing ----------------

def filter_points(pc, tsunix, teunix, t_traj_min, t_traj_max):
    """Apply MATLAB-equivalent range / intensity / time / trajectory filters.

    Returns (xyz, intensity, tunix) — all masked to the surviving points.
    """
    xyz = np.column_stack([pc["x"], pc["y"], pc["z"]]).astype(np.float32)
    intensity = pc["intensity"]
    tunix = pc["timestamp"]
    rng = np.linalg.norm(xyz, axis=1)

    # MATLAB reject mask was rng<=min OR rng>=max OR int<=th OR t<=ts OR t>te;
    # the complement is the keep mask used here.
    keep = (
        (rng > RNG_MIN)
        & (rng < RNG_MAX)
        & (intensity > INTENSITY_TH)
        & (tunix > tsunix)
        & (tunix <= teunix)
    )
    # MATLAB interp1 returns NaN outside the trajectory range, and pcwrite
    # silently drops NaN points -> equivalent to clipping here.
    keep &= (tunix >= t_traj_min) & (tunix <= t_traj_max)
    return xyz[keep], intensity[keep], tunix[keep]


def interpolate_pose(tunix, timeunix, pos, quat_xyzw):
    """Linear-interp position and slerp orientation at each `tunix`.

    np.interp is used instead of scipy.interpolate.interp1d which has a known
    failure mode on huge query arrays in scipy 1.17.
    """
    pos_interp = np.empty((len(tunix), 3), dtype=np.float32)
    for k in range(3):
        pos_interp[:, k] = np.interp(tunix, timeunix, pos[:, k])
    quat_interp = Slerp(timeunix, Rotation.from_quat(quat_xyzw))(tunix)
    return pos_interp, quat_interp


def transform_to_world(xyz_sensor, pos_interp, quat_interp):
    """Sensor frame -> world frame, dropping any NaN/Inf-valued points.

    Equivalent to MATLAB `rotateframe(conj(q), xyz) + p` (active rotation by q).
    Returns (xyz_world, finite_mask) where the mask is needed by the caller to
    align other per-point arrays (e.g. intensity).
    """
    xyz_world = quat_interp.apply(xyz_sensor).astype(np.float32) + pos_interp
    finite = np.isfinite(xyz_world).all(axis=1)
    if not finite.all():
        print(f"  dropping {int((~finite).sum())} NaN/Inf points")
    return xyz_world[finite], finite


# ---------------- Colorization Processing ----------------


def apply_pixel_colors_to_vertices_vectorized(
    image,
    rot_image,
    pos,
    K,
    Verticies,
    Z
    #K_RGB,
    #RGB_image
):
    """
    Assign pixel colors to vertices using simple depth-based occlusion.

    For each image pixel:
        1. Find all vertices projected into that pixel.
        2. Find the closest vertex in camera-space depth.
        3. Apply the pixel color to that closest vertex.
        4. Apply the same color to vertices within Z depth units
           behind the closest vertex.

    Parameters
    ----------
    image : np.ndarray
        Image of shape (height, width, 3).

    height : int
        Image height.

    width : int
        Image width.

    rot_image : np.ndarray
        Camera rotation matrix, shape (3, 3).

    pos : np.ndarray
        Camera position, shape (3,).

    K : np.ndarray
        OpenCV camera intrinsic matrix:

            [[fx,  0, cx],
             [ 0, fy, cy],
             [ 0,  0,  1]]

    Verticies : np.ndarray
        Vertex array. Columns 0:3 are XYZ coordinates and
        columns 3:6 are RGB colors.

    Z : float
        Depth thickness used to tolerate noisy geometry.

        Z = 0:
            Only the closest vertex in each pixel receives
            the pixel color.

        Z > 0:
            Vertices up to Z units behind the closest vertex
            also receive the pixel color.

    Returns
    -------
    np.ndarray
        Updated Verticies array.
    """

    # Image info
    height, width, _ = image.shape
    # ------------------------------------------------------------
    # 1. Camera intrinsics
    # ------------------------------------------------------------
    fx = K[0, 0]
    fy = K[1, 1]
    cx = K[0, 2]
    cy = K[1, 2]

    # ------------------------------------------------------------
    # 2. Transform vertices into camera coordinates
    # ------------------------------------------------------------
    verts_world = Verticies[:, :3]

    verts_cam = (
        rot_image.T @ (verts_world - pos).T
    ).T

    x = verts_cam[:, 0]
    y = verts_cam[:, 1]
    depth = verts_cam[:, 2]

    # Only vertices in front of camera
    valid = (depth > 0) & (depth < 20)

    idx_valid = np.where(valid)[0]

    x = x[valid]
    y = y[valid]
    depth = depth[valid]

    if len(idx_valid) == 0:
        return Verticies

    # ------------------------------------------------------------
    # 3. Project vertices using OpenCV intrinsics
    # ------------------------------------------------------------
    u = fx * (x / depth) + cx
    v = fy * (y / depth) + cy

    # ------------------------------------------------------------
    # 4. Keep vertices inside image
    # ------------------------------------------------------------
    in_bounds = (
        (u >= 0)
        & (u < width)
        & (v >= 0)
        & (v < height)
    )

    u = u[in_bounds]
    v = v[in_bounds]
    depth = depth[in_bounds]
    idx_valid = idx_valid[in_bounds]

    if len(idx_valid) == 0:
        return Verticies

    # ------------------------------------------------------------
    # 5. Determine which pixel each vertex belongs to
    # ------------------------------------------------------------
    px = np.floor(u).astype(int)
    py = np.floor(v).astype(int)

    pixel_indices = py * width + px

    # ------------------------------------------------------------
    # 6. Sort vertices by pixel and then by depth
    # ------------------------------------------------------------
    #
    # The first vertex in each pixel group will therefore be
    # the closest vertex to the camera.
    #
    order = np.lexsort((depth, pixel_indices))

    pixel_indices = pixel_indices[order]
    depth = depth[order]
    idx_valid = idx_valid[order]

    # ------------------------------------------------------------
    # 7. Find the closest depth for every pixel
    # ------------------------------------------------------------
    unique_pixels, start_idx, counts = np.unique(
        pixel_indices,
        return_index=True,
        return_counts=True
    )

    # Since the vertices are sorted by depth within each pixel,
    # the first entry of each group is the closest vertex.
    closest_depth = depth[start_idx]

    # ------------------------------------------------------------
    # 8. Determine which vertices receive the pixel color
    # ------------------------------------------------------------
    #
    # Map each vertex to the closest depth of its pixel.
    #
    group_ids = np.repeat(
        np.arange(len(unique_pixels)),
        counts
    )

    closest_depth_per_vertex = closest_depth[group_ids]

    # A vertex is visible/colorable if it is no more than Z
    # behind the closest vertex.
    #
    # Because the vertices are sorted by depth, there cannot be
    # be a vertex in front of closest_depth_per_vertex.
    keep_mask = (
        depth <= closest_depth_per_vertex + Z
    )

    selected_vertices = idx_valid[keep_mask]
    selected_pixels = pixel_indices[keep_mask]

    # ------------------------------------------------------------
    # 9. Assign pixel colors
    # ------------------------------------------------------------

    pixel_colors = image.reshape(-1, 3)[selected_pixels].astype(np.float32)

    existing_colors = Verticies[selected_vertices, 3:6].astype(np.float32)

    # Identify vertices that already have a color
    has_color = np.any(existing_colors != 0, axis=1)

    # Calculate updated colors
    new_colors = np.where(
        has_color[:, None],
        (existing_colors + pixel_colors) / 2.0,
        pixel_colors
    )

    # Update vertices
    Verticies[selected_vertices, 3:6] = new_colors

    return Verticies


def refine_lidar_camera_rotation(
    RGB_image,
    Verticies,
    rot_image,
    pos,
    K_RGB,
    lidar_edge_mask=None,
    max_rotation_deg=15.0,
    max_iterations=1500,
    sample_size=30000,
    max_range=10.0,
    min_range=1.0,
    max_edge_distance=12.0,
    grid_x=8,
    grid_y=6,
    min_cell_points=10,
    min_valid_cells=4,
    coverage_weight=0.0,
    regularization=0.05,
    pyramid_scales=(0.25, 0.5, 1.0),
    num_starts=9,
    refine_top_k=3,
    robust_scale=3.0,
    random_seed=42,
):
    """
    Coarse-to-fine, multi-start LiDAR-to-RGB rotation refinement.

    rot_image maps camera coordinates to world coordinates.
    pos is camera position in world coordinates.

    Optimizes a camera-coordinate rotation correction.

    Main features:
        - Multi-start Powell optimization.
        - Coarse-to-fine image pyramid.
        - Smooth robust edge-distance loss.
        - Fixed spatial balancing using initial image positions.
        - No coverage maximization penalty.
        - Penalizes initially visible points leaving the image.
        - Constrains total rotation magnitude.

    Notes:
        coverage_weight, min_cell_points and min_valid_cells
        are retained for compatibility with the previous
        function signature, but are no longer used.

        If lidar_edge_mask is None, all valid LiDAR points
        are used. Supplying a geometric edge mask is preferable.
    """

    # --------------------------------------------------
    # 1. Input preparation
    # --------------------------------------------------

    height, width = RGB_image.shape[:2]

    points = np.asarray(
        Verticies[:, :3],
        dtype=np.float64
    )

    pos = np.asarray(pos, dtype=np.float64)

    rot_image = np.asarray(
        rot_image,
        dtype=np.float64
    )

    K_RGB = np.asarray(
        K_RGB,
        dtype=np.float64
    )

    if max_rotation_deg <= 0:
        raise ValueError("max_rotation_deg must be positive.")

    if sample_size < 100:
        raise ValueError("sample_size must be at least 100.")

    if grid_x < 1 or grid_y < 1:
        raise ValueError("Grid dimensions must be positive.")

    if refine_top_k < 1:
        raise ValueError("refine_top_k must be at least 1.")

    if robust_scale <= 0 or max_edge_distance <= 0:
        raise ValueError("Distance parameters must be positive.")

    # --------------------------------------------------
    # 2. Extract RGB edges
    # --------------------------------------------------

    if RGB_image.ndim == 2:
        gray = RGB_image.copy()
    else:
        gray = cv2.cvtColor(
            RGB_image,
            cv2.COLOR_RGB2GRAY
        )

    gray = cv2.GaussianBlur(
        gray,
        (5, 5),
        1.0
    )

    edges = cv2.Canny(
        gray,
        50,
        150
    )

    if not np.any(edges):
        raise ValueError(
            "No RGB edges detected. Check image contrast "
            "or adjust the Canny thresholds."
        )

    # --------------------------------------------------
    # 3. Select valid LiDAR points
    # --------------------------------------------------

    valid = np.all(
        np.isfinite(points),
        axis=1
    )

    if lidar_edge_mask is not None:

        lidar_edge_mask = np.asarray(
            lidar_edge_mask,
            dtype=bool
        )

        if len(lidar_edge_mask) != len(points):
            raise ValueError(
                "lidar_edge_mask must match the number of vertices."
            )

        valid &= lidar_edge_mask

    else:
        warnings.warn(
            "No lidar_edge_mask supplied. All valid LiDAR "
            "points will be used as edge candidates."
        )

    points = points[valid]

    if len(points) < 100:
        raise ValueError("Too few valid LiDAR points.")

    # --------------------------------------------------
    # 4. Transform to initial camera coordinates
    # --------------------------------------------------

    points_cam0 = (
        rot_image.T @ (points - pos).T
    ).T

    depth0 = points_cam0[:, 2]

    range0 = np.linalg.norm(
        points_cam0,
        axis=1
    )

    valid = (
        (depth0 > 0.5)
        & (range0 >= min_range)
        & (range0 <= max_range)
    )

    points_cam0 = points_cam0[valid]

    if len(points_cam0) < 100:
        raise ValueError(
            "Too few LiDAR points within the camera range."
        )

    # --------------------------------------------------
    # 5. Project initial points
    # --------------------------------------------------

    fx = K_RGB[0, 0]
    fy = K_RGB[1, 1]
    cx = K_RGB[0, 2]
    cy = K_RGB[1, 2]

    depth = points_cam0[:, 2]

    u0 = fx * points_cam0[:, 0] / depth + cx
    v0 = fy * points_cam0[:, 1] / depth + cy

    initial_inside = (
        (u0 >= 1)
        & (u0 < width - 2)
        & (v0 >= 1)
        & (v0 < height - 2)
    )

    points_cam0 = points_cam0[initial_inside]

    u0 = u0[initial_inside]
    v0 = v0[initial_inside]

    if len(points_cam0) < 100:
        raise ValueError(
            "Too few LiDAR points initially inside the RGB image."
        )

    # --------------------------------------------------
    # 6. Deterministic subsampling
    # --------------------------------------------------

    if len(points_cam0) > sample_size:

        rng = np.random.default_rng(random_seed)

        indices = rng.choice(
            len(points_cam0),
            size=sample_size,
            replace=False
        )

        points_cam0 = points_cam0[indices]

        u0 = u0[indices]
        v0 = v0[indices]

    n_points = len(points_cam0)

    print(
        f"\nRotation refinement using {n_points:,} LiDAR points"
    )

    # --------------------------------------------------
    # 7. Fixed spatial balancing
    # --------------------------------------------------

    # Assign each point to a cell using its INITIAL
    # projected position.

    cell_x = np.clip(
        (u0 / width * grid_x).astype(int),
        0,
        grid_x - 1
    )

    cell_y = np.clip(
        (v0 / height * grid_y).astype(int),
        0,
        grid_y - 1
    )

    cell_indices = (
        cell_y * grid_x + cell_x
    )

    cell_counts = np.bincount(
        cell_indices,
        minlength=grid_x * grid_y
    )

    # Each initially occupied cell contributes equally.
    # These weights never change during optimization.

    point_weights = (
        1.0 / cell_counts[cell_indices]
    )

    point_weights /= np.sum(point_weights)

    occupied_cells = np.count_nonzero(cell_counts)

    # --------------------------------------------------
    # 8. Build image pyramid distance maps
    # --------------------------------------------------

    pyramid = []

    scales = sorted(
        set(float(s) for s in pyramid_scales)
    )

    if not scales or any(s <= 0 or s > 1 for s in scales):
        raise ValueError(
            "pyramid_scales must contain values in (0, 1]."
        )

    if not np.isclose(scales[-1], 1.0):
        scales.append(1.0)

    for scale in scales:

        scaled_width = max(
            1,
            int(round(width * scale))
        )

        scaled_height = max(
            1,
            int(round(height * scale))
        )

        if scale == 1.0:

            scaled_edges = edges

        else:

            scaled_edges = cv2.resize(
                edges,
                (scaled_width, scaled_height),
                interpolation=cv2.INTER_AREA
            )

            scaled_edges = (
                scaled_edges > 0
            ).astype(np.uint8) * 255

        if not np.any(scaled_edges):
            raise ValueError(
                f"No RGB edges available at pyramid scale {scale}."
            )

        distance_map = distance_transform_edt(
            scaled_edges == 0
        ).astype(np.float32)

        sx = scaled_width / width
        sy = scaled_height / height

        pyramid.append({
            "scale": scale,
            "distance_map": distance_map,
            "fx": fx * sx,
            "fy": fy * sy,
            "cx": cx * sx,
            "cy": cy * sy,
            "width": scaled_width,
            "height": scaled_height,
            "distance_limit": max_edge_distance * min(sx, sy),
            "robust_scale": robust_scale * min(sx, sy),
        })

    # --------------------------------------------------
    # 9. Rotation parameterization
    # --------------------------------------------------

    limit = np.deg2rad(max_rotation_deg)

    # The optimizer operates in normalized coordinates.
    #
    # Every vector x is mapped into a rotation vector
    # whose magnitude cannot exceed the requested limit.

    def decode_rotation(x):

        x = np.asarray(
            x,
            dtype=np.float64
        )

        magnitude = np.linalg.norm(x)

        if magnitude > 1.0:
            x = x / magnitude

        return x * limit

    # --------------------------------------------------
    # 10. Objective function
    # --------------------------------------------------

    def make_objective(level):

        distance_map = level["distance_map"]

        fx_s = level["fx"]
        fy_s = level["fy"]
        cx_s = level["cx"]
        cy_s = level["cy"]

        w = level["width"]
        h = level["height"]

        distance_limit = level["distance_limit"]
        robust = level["robust_scale"]

        def objective(x):

            delta_rotvec = decode_rotation(x)

            R_delta = Rotation.from_rotvec(
                delta_rotvec
            ).as_matrix()

            # Apply rotation correction in camera coordinates.

            p = (
                R_delta.T @ points_cam0.T
            ).T

            depth = p[:, 2]

            front = (
                np.isfinite(depth)
                & (depth > 0.5)
            )

            # All points remain in the objective.
            # Invalid and out-of-frame points receive
            # the maximum distance penalty.

            distances = np.full(
                n_points,
                distance_limit,
                dtype=np.float64
            )

            if np.any(front):

                indices = np.flatnonzero(front)

                pf = p[front]
                df = depth[front]

                u = fx_s * pf[:, 0] / df + cx_s
                v = fy_s * pf[:, 1] / df + cy_s

                inside = (
                    np.isfinite(u)
                    & np.isfinite(v)
                    & (u >= 0)
                    & (u < w - 1)
                    & (v >= 0)
                    & (v < h - 1)
                )

                if np.any(inside):

                    ui = u[inside]
                    vi = v[inside]

                    sampled_distances = map_coordinates(
                        distance_map,
                        [vi, ui],
                        order=1,
                        mode="nearest"
                    )

                    distances[indices[inside]] = sampled_distances

            # --------------------------------------------------
            # Smooth robust distance loss
            # --------------------------------------------------

            # Pseudo-Huber-style loss:
            #
            # sqrt(d^2 + c^2) - c
            #
            # Approximately quadratic near zero,
            # approximately linear for large distances.

            robust_distances = (
                np.sqrt(
                    distances**2 + robust**2
                ) - robust
            )

            alignment_error = np.sum(
                point_weights * robust_distances
            )

            # --------------------------------------------------
            # Rotation regularization
            # --------------------------------------------------

            rotation_penalty = (
                regularization
                * np.sum(delta_rotvec**2)
                / (limit**2 + 1e-12)
            )

            return (
                alignment_error
                + rotation_penalty
            )

        return objective

    # --------------------------------------------------
    # 11. Multi-start initialization
    # --------------------------------------------------

    rng = np.random.default_rng(random_seed)

    initial_guesses = [
        np.zeros(3)
    ]

    # Axis-aligned initial guesses.

    for axis in range(3):

        for sign in (-1, 1):

            guess = np.zeros(3)

            guess[axis] = (
                sign * 0.5 * limit
            )

            initial_guesses.append(guess)

    # Additional random initial guesses.

    while len(initial_guesses) < num_starts:

        direction = rng.normal(
            size=3
        )

        direction /= (
            np.linalg.norm(direction) + 1e-12
        )

        magnitude = rng.uniform(
            0.2,
            0.9
        ) * limit

        initial_guesses.append(
            direction * magnitude
        )

    # Convert rotation vectors into normalized
    # optimizer coordinates.

    candidates = [
        guess / limit
        for guess in initial_guesses
    ]

    # --------------------------------------------------
    # 12. Coarse-to-fine optimization
    # --------------------------------------------------

    final_results = []

    for level_index, level in enumerate(pyramid):

        print(
            f"\nOptimizing at image scale: {level['scale']:.2f}"
        )

        objective = make_objective(level)

        optimized_candidates = []

        # At the first level, evaluate all starting guesses.
        # At subsequent levels, refine the best candidates.

        for start in candidates:

            result = minimize(
                objective,
                x0=start,
                method="Powell",
                bounds=[
                    (-1.0, 1.0),
                    (-1.0, 1.0),
                    (-1.0, 1.0),
                ],
                options={
                    "maxiter": max_iterations,
                    "xtol": 1e-4,
                    "ftol": 1e-5,
                }
            )

            optimized_candidates.append(result)

        # Keep only the best solutions for the next scale.

        optimized_candidates.sort(
            key=lambda r: r.fun
        )

        optimized_candidates = optimized_candidates[
            :refine_top_k
        ]

        candidates = [
            r.x.copy()
            for r in optimized_candidates
        ]

        best = optimized_candidates[0]

        print(
            "Best objective:",
            round(best.fun, 5)
        )

        print(
            "Best correction (degrees):",
            np.round(
                np.rad2deg(
                    decode_rotation(best.x)
                ),
                4
            )
        )

        final_results = optimized_candidates

    # --------------------------------------------------
    # 13. Final result
    # --------------------------------------------------

    result = final_results[0]

    delta_rotvec = decode_rotation(
        result.x
    )

    R_delta = Rotation.from_rotvec(
        delta_rotvec
    ).as_matrix()

    R_refined = (
        rot_image @ R_delta
    )

    # --------------------------------------------------
    # 14. Diagnostics
    # --------------------------------------------------

    full_objective = make_objective(
        pyramid[-1]
    )

    initial_objective = full_objective(
        np.zeros(3)
    )

    final_objective = full_objective(
        result.x
    )

    def calculate_metrics(delta):

        R = Rotation.from_rotvec(
            delta
        ).as_matrix()

        p = (
            R.T @ points_cam0.T
        ).T

        depth = p[:, 2]

        front = (
            np.isfinite(depth)
            & (depth > 0.5)
        )

        u = np.zeros(n_points)
        v = np.zeros(n_points)

        u[front] = (
            fx * p[front, 0] / depth[front] + cx
        )

        v[front] = (
            fy * p[front, 1] / depth[front] + cy
        )

        inside = (
            front
            & (u >= 0)
            & (u < width - 1)
            & (v >= 0)
            & (v < height - 1)
        )

        distances = np.full(
            n_points,
            max_edge_distance,
            dtype=np.float64
        )

        if np.any(inside):

            distances[inside] = map_coordinates(
                pyramid[-1]["distance_map"],
                [v[inside], u[inside]],
                order=1,
                mode="nearest"
            )

        weighted_error = np.sum(
            point_weights * distances
        )

        return {
            "mean_edge_distance": weighted_error,
            "coverage": np.mean(inside),
            "visible_points": np.count_nonzero(inside),
            "occupied_cells": occupied_cells,
        }

    initial_metrics = calculate_metrics(
        np.zeros(3)
    )

    final_metrics = calculate_metrics(
        delta_rotvec
    )

    print("\n--- Rotation Refinement ---")

    print("Success:", result.success)
    print("Message:", result.message)

    print(
        "Initial robust objective:",
        round(initial_objective, 5)
    )

    print(
        "Final robust objective:",
        round(final_objective, 5)
    )

    print(
        "Initial weighted edge distance:",
        round(
            initial_metrics["mean_edge_distance"],
            4
        ),
        "pixels"
    )

    print(
        "Final weighted edge distance:",
        round(
            final_metrics["mean_edge_distance"],
            4
        ),
        "pixels"
    )

    print(
        "Initial point coverage:",
        round(
            initial_metrics["coverage"] * 100,
            2
        ),
        "%"
    )

    print(
        "Final point coverage:",
        round(
            final_metrics["coverage"] * 100,
            2
        ),
        "%"
    )

    print(
        "Visible points:",
        final_metrics["visible_points"],
        "/",
        n_points
    )

    print(
        "Initially occupied image cells:",
        occupied_cells
    )

    print(
        "Rotation correction (degrees):",
        np.round(
            np.rad2deg(delta_rotvec),
            4
        )
    )

    print(
        "Total correction magnitude (degrees):",
        round(
            np.rad2deg(
                np.linalg.norm(delta_rotvec)
            ),
            4
        )
    )

    print("Iterations:", result.nit)
    print("Function evaluations:", result.nfev)

    # Attach useful diagnostic measurements to the result.

    result.initial_objective = initial_objective
    result.final_objective = final_objective
    result.initial_metrics = initial_metrics
    result.final_metrics = final_metrics

    return R_refined, delta_rotvec, result


def extract_lidar_edge_mask(
    Verticies,
    k_neighbors=20,
    edge_percentile=90,
    min_edge_score=0.05,
    normal_weight=0.65,
    curvature_weight=0.35,
    batch_size=10000,
):
    """
    Extract geometric edge candidates from an unorganized
    LiDAR point cloud using local PCA and normal variation.

    Parameters
    ----------
    Verticies : ndarray
        Point cloud vertices, with XYZ in the first 3 columns.

    k_neighbors : int
        Number of nearest neighbors used for local PCA.

    edge_percentile : float
        Percentile used to select stronger geometric edges.
        For example, 90 selects approximately the strongest
        10 percent of valid edge scores.

    min_edge_score : float
        Minimum absolute edge score.

    normal_weight : float
        Weight assigned to local normal variation.

    curvature_weight : float
        Weight assigned to local surface variation.

    batch_size : int
        Number of points processed simultaneously.

    Returns
    -------
    edge_mask : ndarray(bool)
        Boolean mask matching the original Verticies array.

    edge_scores : ndarray(float)
        Geometric edge score for each original point.
        Invalid points receive a score of zero.

    normals : ndarray(float)
        Estimated local surface normals.
        Invalid points receive NaN.
    """

    # --------------------------------------------------
    # 1. Prepare points
    # --------------------------------------------------

    points = np.asarray(
        Verticies[:, :3],
        dtype=np.float64
    )

    n_original = len(points)

    finite_mask = np.all(
        np.isfinite(points),
        axis=1
    )

    valid_indices = np.flatnonzero(
        finite_mask
    )

    valid_points = points[finite_mask]

    n = len(valid_points)

    if n < max(100, k_neighbors + 1):
        raise ValueError(
            "Too few valid points for geometric edge extraction."
        )

    if k_neighbors < 6:
        raise ValueError(
            "k_neighbors should be at least 6."
        )

    if not 0 < edge_percentile < 100:
        raise ValueError(
            "edge_percentile must be between 0 and 100."
        )

    if normal_weight < 0 or curvature_weight < 0:
        raise ValueError(
            "Feature weights must be non-negative."
        )

    weight_sum = normal_weight + curvature_weight

    if weight_sum <= 0:
        raise ValueError(
            "At least one feature weight must be positive."
        )

    normal_weight /= weight_sum
    curvature_weight /= weight_sum

    k = min(k_neighbors, n - 1)

    print(
        f"Extracting geometric edges from {n:,} points..."
    )

    # --------------------------------------------------
    # 2. Build KD-tree
    # --------------------------------------------------

    tree = cKDTree(valid_points)

    # Find nearest neighbors.
    #
    # The first neighbor is normally the point itself,
    # so we discard it.

    _, neighbor_indices = tree.query(
        valid_points,
        k=k + 1,
        workers=-1
    )

    neighbor_indices = neighbor_indices[:, 1:]

    # --------------------------------------------------
    # 3. Estimate local normals using PCA
    # --------------------------------------------------

    normals_valid = np.zeros(
        (n, 3),
        dtype=np.float64
    )

    curvature = np.zeros(
        n,
        dtype=np.float64
    )

    for start in range(0, n, batch_size):

        end = min(
            start + batch_size,
            n
        )

        indices = neighbor_indices[start:end]

        neighbors = valid_points[indices]

        # Center local neighborhoods.

        centered = (
            neighbors
            - np.mean(neighbors, axis=1, keepdims=True)
        )

        # Covariance matrices.

        covariance = np.einsum(
            "bki,bkj->bij",
            centered,
            centered
        ) / k

        # Eigenvalues are sorted ascending.
        # Eigenvector corresponding to smallest eigenvalue
        # represents the estimated surface normal.

        eigenvalues, eigenvectors = np.linalg.eigh(
            covariance
        )

        eigenvalues = np.maximum(
            eigenvalues,
            0.0
        )

        normals_valid[start:end] = (
            eigenvectors[:, :, 0]
        )

        total_variation = np.sum(
            eigenvalues,
            axis=1
        )

        curvature[start:end] = (
            eigenvalues[:, 0]
            / (total_variation + 1e-12)
        )

    # --------------------------------------------------
    # 4. Calculate normal variation
    # --------------------------------------------------

    normal_variation = np.zeros(
        n,
        dtype=np.float64
    )

    for start in range(0, n, batch_size):

        end = min(
            start + batch_size,
            n
        )

        indices = neighbor_indices[start:end]

        center_normals = normals_valid[start:end]

        neighbor_normals = normals_valid[indices]

        # Dot products between center normals
        # and neighboring normals.

        dot_products = np.sum(
            center_normals[:, None, :]
            * neighbor_normals,
            axis=2
        )

        # Ignore normal direction ambiguity.

        dot_products = np.clip(
            np.abs(dot_products),
            0.0,
            1.0
        )

        normal_variation[start:end] = np.mean(
            1.0 - dot_products,
            axis=1
        )

    # --------------------------------------------------
    # 5. Combine geometric features
    # --------------------------------------------------

    edge_scores_valid = (
        normal_weight * normal_variation
        + curvature_weight * curvature
    )

    # --------------------------------------------------
    # 6. Determine edge threshold
    # --------------------------------------------------

    threshold = max(
        min_edge_score,
        np.percentile(
            edge_scores_valid,
            edge_percentile
        )
    )

    edge_mask_valid = (
        edge_scores_valid >= threshold
    )

    # --------------------------------------------------
    # 7. Restore original point indexing
    # --------------------------------------------------

    edge_mask = np.zeros(
        n_original,
        dtype=bool
    )

    edge_scores = np.zeros(
        n_original,
        dtype=np.float64
    )

    normals = np.full(
        (n_original, 3),
        np.nan,
        dtype=np.float64
    )

    edge_mask[valid_indices] = edge_mask_valid

    edge_scores[valid_indices] = edge_scores_valid

    normals[valid_indices] = normals_valid

    # --------------------------------------------------
    # 8. Diagnostics
    # --------------------------------------------------

    print("\n--- LiDAR Edge Extraction ---")

    print(
        "Valid points:",
        n
    )

    print(
        "Selected edge points:",
        np.count_nonzero(edge_mask)
    )

    print(
        "Edge percentage:",
        round(
            100 * np.mean(edge_mask[finite_mask]),
            2
        ),
        "%"
    )

    print(
        "Edge score threshold:",
        round(threshold, 6)
    )

    print(
        "Mean normal variation:",
        round(
            np.mean(normal_variation),
            6
        )
    )

    print(
        "Mean surface variation:",
        round(
            np.mean(curvature),
            6
        )
    )

    return edge_mask, edge_scores, normals


def filename_to_unix(filename):
    # Remove extension
    name = os.path.splitext(filename)[0]
    
    # Split parts
    parts = name.split('_')
    
    # Extract date, time, milliseconds
    date_part = parts[0]        # YYYYMMDD
    time_part = parts[1]        # HHMMSS
    millis_part = parts[2]      # milliseconds
    
    # Combine into datetime string
    dt_str = f"{date_part}{time_part}{millis_part}"
    
    # Parse into datetime object
    dt = datetime.strptime(dt_str, "%Y%m%d%H%M%S%f")
    
    # Convert to Unix timestamp (seconds)
    unix_time = dt.timestamp()
    
    return unix_time

def indexfromtime(times, timestamp):
    # Find the closest index
    times_dist = np.absolute(times - timestamp)
    # Get least deviation
    return np.argmin(times_dist)


# ---------------- Output ----------------


def save_gnss_enhanced_trajectory(
    path: Path,
    tlio,
    x_est,
    q_est,
    enugpsi,
    stati,
    gnss_used,
):
    """
    Save the optimized GNSS-enhanced trajectory as CSV.

    gnss_used indicates whether a GNSS factor was actually
    added to the corresponding pose in the factor graph.
    """

    rpy = Rotation.from_quat(q_est).as_euler(
        "xyz",
        degrees=True,
    )

    df = pd.DataFrame({
        "timestamp_gpst": tlio,

        "x": x_est[:, 0],
        "y": x_est[:, 1],
        "z": x_est[:, 2],

        "qx": q_est[:, 0],
        "qy": q_est[:, 1],
        "qz": q_est[:, 2],
        "qw": q_est[:, 3],

        "roll_deg": rpy[:, 0],
        "pitch_deg": rpy[:, 1],
        "yaw_deg": rpy[:, 2],

        "gnss_available": gnss_used,

        "gnss_status": stati,

        "gnss_e": enugpsi[:, 0],
        "gnss_n": enugpsi[:, 1],
        "gnss_u": enugpsi[:, 2],
    })

    df.to_csv(path, index=False)

    print(f"Saved GNSS-enhanced trajectory: {path}")


def write_ply(path: Path, xyz: np.ndarray, intensity: np.ndarray):
    """Binary little-endian PLY with `float x, y, z + uchar intensity`."""
    vertex = np.empty(
        len(xyz),
        dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "u1")],
    )
    vertex["x"] = xyz[:, 0]
    vertex["y"] = xyz[:, 1]
    vertex["z"] = xyz[:, 2]
    vertex["intensity"] = intensity
    PlyData(
        [PlyElement.describe(vertex, "vertex")],
        text=False,
        byte_order="<",
    ).write(path)

def save_ply_rgb(vertices, intensity, path):
    """
    Save XYZ + RGB + intensity as a PLY file.

    vertices: (N, 6) array [x, y, z, r, g, b]
    intensity: (N,) array
    """

    vertex = np.empty(
        len(vertices),
        dtype=[
            ("x", "<f4"),
            ("y", "<f4"),
            ("z", "<f4"),
            ("red", "u1"),
            ("green", "u1"),
            ("blue", "u1"),
            ("intensity", "u1"),
        ],
    )

    vertex["x"] = vertices[:, 0]
    vertex["y"] = vertices[:, 1]
    vertex["z"] = vertices[:, 2]

    rgb = vertices[:, 3:6].astype(np.uint8)

    vertex["red"] = rgb[:, 0]
    vertex["green"] = rgb[:, 1]
    vertex["blue"] = rgb[:, 2]

    vertex["intensity"] = intensity.astype(np.uint8)

    el = PlyElement.describe(vertex, "vertex")
    PlyData([el], text=False, byte_order="<").write(path)

    print(f"Saved {len(vertices)} vertices with RGB color to {path}")

# ---------------- Debug ------------------------


def visualize_lidar_projection(
    RGB_image,
    Verticies,
    rot_image,
    pos,
    K_RGB,
    max_range=40.0,
    sample_size=300000,
):
    """
    Overlay projected LiDAR points onto an RGB image.
    """

    height, width = RGB_image.shape[:2]

    points = Verticies[:, :3]

    points_cam = (
        rot_image.T @ (points - pos).T
    ).T

    depth = points_cam[:, 2]

    ranges = np.linalg.norm(
        points_cam,
        axis=1
    )

    valid = (
        (depth > 0.5)
        & (ranges < max_range)
        & np.isfinite(depth)
    )

    points_cam = points_cam[valid]
    depth = depth[valid]

    if len(points_cam) > sample_size:

        rng = np.random.default_rng(42)

        idx = rng.choice(
            len(points_cam),
            sample_size,
            replace=False
        )

        points_cam = points_cam[idx]
        depth = depth[idx]

    u = (
        K_RGB[0, 0] * points_cam[:, 0] / depth
        + K_RGB[0, 2]
    )

    v = (
        K_RGB[1, 1] * points_cam[:, 1] / depth
        + K_RGB[1, 2]
    )

    # Round coordinates first
    u = np.rint(u).astype(int)
    v = np.rint(v).astype(int)

    # Check image boundaries after rounding
    inside = (
        (u >= 0)
        & (u < width)
        & (v >= 0)
        & (v < height)
    )

    u = u[inside]
    v = v[inside]

    # Create overlay
    overlay = RGB_image.copy()

    # Color points according to distance
    colors = cv2.applyColorMap(
        np.linspace(
            0, 255, len(u), dtype=np.uint8
        ).reshape(-1, 1),
        cv2.COLORMAP_TURBO
    )

    # OpenCV uses BGR, convert colors to RGB
    colors = colors[:, 0, ::-1]

    point_radius = 5

    kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE,
        (2 * point_radius + 1, 2 * point_radius + 1)
    )

    # Create separate color channels
    for c in range(3):
        channel = np.zeros((height, width), dtype=np.uint8)

        channel[v, u] = colors[:, c]

        channel = cv2.dilate(channel, kernel)

        overlay[:, :, c] = np.maximum(
            overlay[:, :, c],
            channel
        )

    return overlay


# ---------------- Point Cloud Input / Output ----------------

def read_ply(path: Path):
    """
    Load an existing PLY point cloud.

    Returns:
        xyz:       (N, 3) float32 world coordinates
        intensity: (N,) uint8 intensity
    """
    ply = PlyData.read(str(path))
    vertex = ply["vertex"].data

    xyz = np.column_stack([
        vertex["x"],
        vertex["y"],
        vertex["z"],
    ]).astype(np.float32)

    if "intensity" in vertex.dtype.names:
        intensity = np.asarray(
            vertex["intensity"], dtype=np.uint8
        )
    else:
        intensity = np.zeros(len(xyz), dtype=np.uint8)

    return xyz, intensity


def save_trajectory(path: Path, tlio, x_est, q_est):
    """
    Save the optimized trajectory required for subsequent colorization.

    This avoids having to rerun the factor graph when colorizing.
    """
    np.savez_compressed(
        path,
        time=tlio,
        position=x_est,
        quaternion=q_est,
    )

    print(f"Saved trajectory: {path}")


def load_trajectory(path: Path):
    """Load the previously saved optimized trajectory."""
    if not path.exists():
        raise FileNotFoundError(
            f"Trajectory file not found: {path}\n"
            "The colorization process requires the optimized "
            "trajectory generated alongside the point cloud."
        )

    data = np.load(path)

    return (
        data["time"],
        data["position"],
        data["quaternion"],
    )


# ---------------- Point Cloud Generation ----------------

def generate_pointcloud(args):
    """
    Generate an uncolored world-coordinate point cloud.

    Performs:
        1. GLIM trajectory loading.
        2. GNSS interpolation and factor graph optimization.
        3. LiDAR MCAP reading.
        4. LiDAR point filtering.
        5. Pose interpolation.
        6. Sensor-to-world transformation.
        7. PLY and optimized trajectory saving.

    Does NOT perform any colorization operations.
    """

    print("\n========================================")
    print("       POINT CLOUD GENERATION")
    print("========================================\n")

    # --------------------------------------------------
    # 1. Load trajectory
    # --------------------------------------------------

    print("Loading GLIM trajectory...")

    tlio, poslio, qlio = read_glim_trajectory(args.glim)

    # --------------------------------------------------
    # 2. GNSS / Factor graph optimization
    # --------------------------------------------------

    gnss_used = np.zeros(len(tlio), dtype=bool)

    enugpsi = np.full((len(tlio), 3), np.nan)
    stati = np.full(len(tlio), np.nan)

    try:
        print("Loading GNSS solution...")

        tgps, enugps, stat_gps = read_gnss_solution(
            args.gnss, ORGLLH
        )

        enugpsi, stati = interpolate_gnss(
            tgps, enugps, stat_gps, tlio
        )

        # Identify trajectory points that actually receive
        # a GNSS factor in the factor graph.

        gnss_used = (
            (stati <= STAT_TH)
            & np.all(np.isfinite(enugpsi), axis=1)
        )

        poslio_trans, qlio_trans = apply_initial_yaw(
            poslio,
            qlio,
            INITIAL_YAW_DEG,
            enugpsi[0],
        )

        print("Building factor graph...")

        graph, initials, loop_pairs = build_factor_graph(
            qlio_trans,
            enugpsi,
            stati,
            qlio,
            poslio,
        )

        results = optimize(graph, initials)

        x_est, rpy_est, q_est = extract_estimates(
            results, len(tlio)
        )

        # Convert trajectory timestamps back to UTC
        # for synchronization with LiDAR timestamps.
        tlio = tlio - LEAP_SEC

        print(f"Loop constraints: {len(loop_pairs)}")

    except Exception as e:

        print(f"GNSS/factor graph unavailable: {e}")
        print("Using raw GLIM trajectory instead.")
    
        tlio = tlio - LEAP_SEC

        x_est = poslio
        q_est = qlio.as_quat()
    
        # No GNSS factors were successfully applied.
        gnss_used = np.zeros(len(tlio), dtype=bool)

        enugpsi = np.full((len(tlio), 3), np.nan)
        stati = np.full(len(tlio), np.nan)

    # --------------------------------------------------
    # 3. Read LiDAR MCAP
    # --------------------------------------------------

    print("\nReading rosbag...")

    t0 = time.perf_counter()

    pc = read_pointcloud(
        args.bag,
        skip=SKIP,
    )

    print(
        f"  total points: {len(pc):,} "
        f"({time.perf_counter() - t0:.2f}s)"
    )

    # --------------------------------------------------
    # 4. Filter LiDAR points
    # --------------------------------------------------

    print("\nSelecting points...")

    xyz, intensity, tunix = filter_points(
        pc,
        tlio[0],
        tlio[-1],
        tlio[0],
        tlio[-1],
    )

    print(
        f"  after filter: {len(xyz):,} / {len(pc):,}"
    )

    # --------------------------------------------------
    # 5. Interpolate trajectory
    # --------------------------------------------------

    print("\nPose interpolation...")

    pos_interp, quat_interp = interpolate_pose(
        tunix,
        tlio,
        x_est,
        q_est,
    )

    # --------------------------------------------------
    # 6. Transform LiDAR points to world coordinates
    # --------------------------------------------------

    print("\nTransforming points to world coordinates...")

    xyz_world, finite = transform_to_world(
        xyz,
        pos_interp,
        quat_interp,
    )

    intensity = intensity[finite]

    # --------------------------------------------------
    # 7. Save uncolored point cloud
    # --------------------------------------------------

    print("\nWriting uncolored point cloud...")

    args.out.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    write_ply(
        args.out,
        xyz_world,
        intensity,
    )

    print(
        f"Saved {len(xyz_world):,} points to {args.out}"
    )

    # --------------------------------------------------
    # 8. Save optimized trajectory for later colorization
    # --------------------------------------------------

    trajectory_path = args.trajectory

    if trajectory_path is None:
        trajectory_path = args.out.with_suffix(".trajectory.npz")

    save_trajectory(
        trajectory_path,
        tlio,
        x_est,
        q_est,
    )

    # --------------------------------------------------
    # 9. Save GNSS-enhanced trajectory as CSV
    # --------------------------------------------------

    csv_path = args.out.with_suffix(".csv")

    save_gnss_enhanced_trajectory(
        csv_path,
        tlio,
        x_est,
        q_est,
        enugpsi,
        stati,
        gnss_used,
    )


# ---------------- Point Cloud Colorization ----------------

def calculate_global_temperature_range(image_dir, image_files):
    """
    Calculate the global minimum and maximum pixel values
    across all normalized IR images.

    Returns:
        TEMP_MIN, TEMP_MAX
    """

    global_min = np.inf
    global_max = -np.inf

    print("\nCalculating global temperature range...")

    for filename in image_files:

        filepath = image_dir / filename

        image = Image.open(filepath).convert("L")

        gray = np.asarray(image, dtype=np.float32)

        image_min = np.min(gray)
        image_max = np.max(gray)

        global_min = min(global_min, image_min)
        global_max = max(global_max, image_max)

    print(f"Global image minimum: {global_min}")
    print(f"Global image maximum: {global_max}")

    # Convert from 8-bit grayscale to normalized [0, 1]
    TEMP_MIN = global_min / 255.0
    TEMP_MAX = global_max / 255.0

    print(f"Temperature normalization range: {TEMP_MIN:.6f} - {TEMP_MAX:.6f}")

    return TEMP_MIN, TEMP_MAX

def colorize_pointcloud(args):
    """
    Load an existing world-coordinate point cloud and colorize it.

    Does NOT perform:
        - MCAP reading
        - GNSS processing
        - Factor graph construction
        - Factor graph optimization
        - LiDAR point filtering
        - LiDAR point transformation

    Performs:
        1. Existing PLY loading.
        2. Optimized trajectory loading.
        3. LiDAR geometric edge mask extraction.
        4. IR/RGB image loading.
        5. Camera pose interpolation.
        6. Camera rotation refinement.
        7. Pixel color assignment.
        8. Colored PLY saving.
    """

    print("\n========================================")
    print("          POINT CLOUD COLORIZATION")
    print("========================================\n")

    # --------------------------------------------------
    # 1. Load existing point cloud
    # --------------------------------------------------

    if args.input is None:
        raise ValueError(
            "Colorization requires an input PLY. "
            "Specify it using --input."
        )

    print(f"Loading point cloud: {args.input}")

    xyz_world, intensity = read_ply(args.input)

    print(f"  loaded {len(xyz_world):,} points")

    # --------------------------------------------------
    # 2. Load previously optimized trajectory
    # --------------------------------------------------

    trajectory_path = args.trajectory

    if trajectory_path is None:
        trajectory_path = args.input.with_suffix(
            ".trajectory.npz"
        )

    print(f"\nLoading trajectory: {trajectory_path}")

    tlio, x_est, q_est = load_trajectory(
        trajectory_path
    )

    # --------------------------------------------------
    # 3. Initialize vertex array
    # --------------------------------------------------

    n = len(xyz_world)

    vertex_stack = np.column_stack([
        xyz_world,
        np.zeros((n, 3), dtype=np.float32),
    ])

    # --------------------------------------------------
    # 4. Extract LiDAR geometric edge mask
    # --------------------------------------------------

    print("\nGenerating LiDAR geometric edge mask...")

    lidar_edge_mask, lidar_edge_scores, lidar_normals = (
        extract_lidar_edge_mask(
            vertex_stack,
            k_neighbors=20,
            edge_percentile=90,
            min_edge_score=0.05,
            normal_weight=0.65,
            curvature_weight=0.35,
        )
    )

    # --------------------------------------------------
    # 5. Find image files
    # --------------------------------------------------

    print("\nFinding images...")

    image_files = sorted([
        filename
        for filename in os.listdir(args.img)
        if filename.lower().endswith(
            "_ir_normalized.tiff"
        )
    ])

    if not image_files:
        raise FileNotFoundError(
            f"No *_IR_normalized.tiff images found in {args.img}"
        )

    image_files = image_files[::args.skip]

    print(f"  images to process: {len(image_files)}")

    # Calculate global temperature range across the entire image set
    TEMP_MIN, TEMP_MAX = calculate_global_temperature_range(
        args.img,
        image_files,
    )

    # --------------------------------------------------
    # 6. Process images
    # --------------------------------------------------

    for filename in image_files:

        filepath = os.path.join(
            args.img,
            filename,
        )

        print(f"\nProcessing file: {filename}")

        # --------------------------------------------------
        # Load and normalize IR image
        # --------------------------------------------------

        image = Image.open(filepath).convert("L")

        gray = np.array(
            image,
            dtype=np.float32,
        )

        # --------------------------------------------------
        # Normalize using a fixed temperature range
        # --------------------------------------------------

        # The input IR images are already batch-normalized.
        # Therefore, we assume their grayscale values have
        # a consistent relationship with temperature.

        gray = gray / 255.0

        # Convert normalized grayscale into temperature.
        temperature = (
            TEMP_MIN
            + gray * (TEMP_MAX - TEMP_MIN)
        )

        # --------------------------------------------------
        # Convert temperature into consistent RGB colors
        # --------------------------------------------------

        colors = np.array([
            [0,   0,   255],   # Blue
            [0,   255, 255],   # Cyan
            [0,   255,   0],   # Green
            [255, 255, 0],     # Yellow
            [255, 0,   0],     # Red
        ], dtype=np.float32)

        # Normalize temperature to [0, 1]
        temperature_normalized = (
            (temperature - TEMP_MIN)
            / (TEMP_MAX - TEMP_MIN)
        )

        # Clamp temperatures outside the selected range
        temperature_normalized = np.clip(
            temperature_normalized,
            0.0,
            1.0,
        )

        # Map to the color gradient
        x = temperature_normalized * (len(colors) - 1)

        idx = np.minimum(
            x.astype(np.int32),
            len(colors) - 2,
        )

        frac = (x - idx)[..., np.newaxis]

        pixels = (
            colors[idx] * (1 - frac)
            + colors[idx + 1] * frac
        ).astype(np.uint8)

        # --------------------------------------------------
        # Load corresponding RGB image
        # --------------------------------------------------

        timestamp_name = filename.split("_IR")[0]

        rgb_filepath = os.path.join(
            args.img,
            f"{timestamp_name}_8b.JPG",
        )

        print(
            f"Corresponding RGB file: "
            f"{os.path.basename(rgb_filepath)}"
        )

        if not os.path.exists(rgb_filepath):
            print("RGB image not found. Skipping.")
            continue

        RGB_image = np.array(
            Image.open(rgb_filepath).convert("RGB")
        )

        # --------------------------------------------------
        # Determine image timestamp
        # --------------------------------------------------

        timestamp = filename_to_unix(filename)

        # Image filename timestamps are UTC.
        # GLIM trajectory timestamps use UTC + LEAP_SEC.
        timestamp_gpst = timestamp #+ LEAP_SEC

        if (
            timestamp_gpst < tlio[0]
            or timestamp_gpst > tlio[-1]
        ):
            print("Image is outside the trajectory time range.")
            continue

        # --------------------------------------------------
        # Interpolate camera position and orientation
        # --------------------------------------------------

        pageposition, quat_interp = interpolate_pose(
            np.array([timestamp_gpst]),
            tlio,
            x_est,
            q_est,
        )

        pageposition = pageposition[0]
        q_lidar = quat_interp[0]

        rot_world = Rotation.from_quat(
            q_lidar.as_quat()
        )

        rot_image = (
            rot_world.as_matrix()
            @ ROT_CAM.as_matrix()
        )

        # --------------------------------------------------
        # Preserve original image orientation correction
        # --------------------------------------------------

        RGB_image = np.rot90(
            RGB_image,
            k=2,
        )

        pixels = np.rot90(
            pixels,
            k=2,
        )

        # --------------------------------------------------
        # Refine camera rotation
        # --------------------------------------------------

        try:

            R_refined, delta_rotvec, result = (
                refine_lidar_camera_rotation(
                    RGB_image=RGB_image,
                    Verticies=vertex_stack,
                    rot_image=rot_image,
                    pos=pageposition,
                    K_RGB=K_RGB,
                    lidar_edge_mask=lidar_edge_mask,

                    max_rotation_deg=ROTATION_MAX_DEG,
                    max_iterations=150,
                    sample_size=ROTATION_SAMPLE_SIZE,

                    max_range=ROTATION_MAX_RANGE,
                    min_range=ROTATION_MIN_RANGE,

                    max_edge_distance=ROTATION_MAX_EDGE_DISTANCE,

                    grid_x=ROTATION_GRID_X,
                    grid_y=ROTATION_GRID_Y,

                    min_cell_points=ROTATION_MIN_CELL_POINTS,
                    min_valid_cells=ROTATION_MIN_VALID_CELLS,

                    coverage_weight=ROTATION_COVERAGE_WEIGHT,
                    regularization=ROTATION_REGULARIZATION,
                )
            )

        except Exception as e:

            print(f"Angle correction failed: {e}")
            R_refined = rot_image

        print(
            "Estimated rotation correction (degrees):",
            np.round(
                np.rad2deg(delta_rotvec),
                4,
            ),
        )

        print(
            "Final alignment objective:",
            result.fun,
        )

        # --------------------------------------------------
        # Apply thermal pixel colors to point cloud
        # --------------------------------------------------

        vertex_stack = (
            apply_pixel_colors_to_vertices_vectorized(
                pixels,
                R_refined,
                pageposition,
                K,
                vertex_stack,
                0.05,
            )
        )

    # --------------------------------------------------
    # 7. Save colored point cloud
    # --------------------------------------------------

    print("\nWriting colored point cloud...")

    args.out.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    save_ply_rgb(
        vertex_stack,
        intensity,
        args.out,
    )

    print(
        f"\nColorization complete."
        f"\nSaved {len(vertex_stack):,} points to {args.out}"
    )


# ---------------- Main Orchestration ----------------

def main(args):

    if args.mode == "generate":

        generate_pointcloud(args)

    elif args.mode == "colorize":

        colorize_pointcloud(args)

    else:

        raise ValueError(
            f"Unknown operating mode: {args.mode}"
        )


# ---------------- Argument Parsing ----------------

def parse_args():

    default_out = (
        "pointcloud_merge.ply"
        if SKIP == 1
        else f"pointcloud_skip{SKIP}.ply"
    )

    p = argparse.ArgumentParser(
        description=(
            "LiDAR point cloud generation and "
            "independent image-based colorization."
        )
    )

    # --------------------------------------------------
    # Operating mode
    # --------------------------------------------------

    p.add_argument(
        "--mode",
        type=str,
        choices=["generate", "colorize"],
        default="generate",
        help=(
            "generate: create an uncolored point cloud; "
            "colorize: load an existing point cloud and colorize it."
        ),
    )

    # --------------------------------------------------
    # Trajectory / GNSS inputs
    # --------------------------------------------------

    p.add_argument(
        "--glim",
        type=Path,
        default=BASEPATH / "traj_lidar.txt",
        help="GLIM trajectory input.",
    )

    p.add_argument(
        "--gnss",
        type=Path,
        default=BASEPATH / "asterx.pos",
        help="RTKLib GNSS solution input.",
    )

    # --------------------------------------------------
    # MCAP input
    # --------------------------------------------------

    p.add_argument(
        "--bag",
        type=Path,
        default=BASEPATH / "lidar_0.mcap",
        help="LiDAR MCAP input. Only required for generation.",
    )

    # --------------------------------------------------
    # Existing point cloud input
    # --------------------------------------------------

    p.add_argument(
        "--input",
        type=Path,
        default=None,
        help=(
            "Existing PLY point cloud. "
            "Required for colorization."
        ),
    )

    # --------------------------------------------------
    # Trajectory sidecar
    # --------------------------------------------------

    p.add_argument(
        "--trajectory",
        type=Path,
        default=None,
        help=(
            "Saved optimized trajectory NPZ. "
            "Defaults to the input/output PLY filename "
            "with a .trajectory.npz extension."
        ),
    )

    # --------------------------------------------------
    # Image directory
    # --------------------------------------------------

    p.add_argument(
        "--img",
        type=Path,
        default=BASEPATH / "img",
        help="Directory containing IR and RGB images.",
    )

    # --------------------------------------------------
    # Output
    # --------------------------------------------------

    p.add_argument(
        "--out",
        type=Path,
        default=None,
        help="Output PLY filename.",
    )

    # --------------------------------------------------
    # Image processing skip
    # --------------------------------------------------

    p.add_argument(
        "--skip",
        type=int,
        default=1,
        help="Process every Nth image during colorization.",
    )

    args = p.parse_args()

    if args.out is None:

        if args.mode == "generate":
            args.out = BASEPATH / default_out

        else:
            if args.input is None:
                p.error("--input is required for colorization.")

            args.out = args.input.with_name(
                args.input.stem + "_colored.ply"
            )

    if args.skip < 1:
        p.error("--skip must be at least 1.")

    return args


if __name__ == "__main__":

    main(parse_args())
