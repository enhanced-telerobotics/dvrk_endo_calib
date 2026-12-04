"""Stereo reconstruction and multi-view breadboard registration, without ROS."""

from collections import Counter
from dataclasses import dataclass
from itertools import permutations

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from dvrk_utils.endoscope import MAX_STEREO_ERROR_PX, apply, transform


PITCH_M = 0.025
TAG_SIDE_M = 0.018
TAG_CORNERS = TAG_SIDE_M / 2 * np.array([
    [-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0],
])


def rigid_fit(model, points):
    """Return the proper rigid transform from model points to observed points."""
    m, p = model.mean(axis=0), points.mean(axis=0)
    u, _, vt = np.linalg.svd((points - p).T @ (model - m))
    u[:, -1] *= np.linalg.det(u @ vt)
    rotation = u @ vt
    return transform(rotation, p - rotation @ m)


def rectangle(holes):
    return PITCH_M / 2 * np.array([
        [-holes[0], -holes[1], 0], [holes[0], -holes[1], 0],
        [holes[0], holes[1], 0], [-holes[0], holes[1], 0],
    ])


def rectangle_candidates(points, reference):
    edges = np.roll(points, -1, axis=0) - points
    lengths = np.linalg.norm(edges, axis=1)
    mean_lengths = (lengths[:2] + lengths[2:]) / 2
    first = int(np.argmax(mean_lengths))
    holes = tuple(int(round(length / PITCH_M)) for length in sorted(mean_lengths, reverse=True))
    if holes[0] <= holes[1] or holes[1] < 1:
        raise ValueError('Circle layout needs a distinct long and short edge on the 25 mm grid.')
    model = rectangle(holes)
    # Try both ends of each long edge and the two possible face normals.
    candidates = []
    for start, step in ((first, 1), (first + 2, 1), (first + 1, -1), (first + 3, -1)):
        order = (start + step * np.arange(4)) % 4
        pose = rigid_fit(model, points[order])
        alignment = np.diag(reference.T @ pose[:3, :3])
        if np.all(alignment > 0.5):
            candidates.append((float(alignment.sum()), order, pose))
    if not candidates:
        raise ValueError('ArUco pose does not agree with the circle rectangle orientation.')
    _, order, pose = max(candidates, key=lambda item: item[0])
    shape_rms = np.sqrt(np.mean(np.sum((apply(pose, model) - points[order])**2, axis=1)))
    if shape_rms > max(0.0025, 0.035 * holes[1] * PITCH_M):
        raise ValueError('The four triangulated circles do not fit the 25 mm grid rectangle.')
    return holes, order, pose, shape_rms


def normalized_ellipse(camera, contour):
    center, widths, angle = cv2.fitEllipse(camera.undistort(contour).astype(np.float32))
    axes = Rotation.from_euler('z', angle, degrees=True).as_matrix()[:2, :2]
    return np.array(center), (axes * (np.array(widths) / 2)**2) @ axes.T


def projected_circle_center(ellipse, normal):
    center, shape = ellipse
    # A circle's projected center is the conic pole of the plane's vanishing line.
    return center - shape @ normal[:2] / (normal[2] + center @ normal[:2])


@dataclass
class Observation:
    holes: tuple[int, int]
    base_from_left: np.ndarray
    base_from_circle_plane: np.ndarray
    left_from_tag: np.ndarray
    normalized_centers: np.ndarray
    stereo_rms_px: float
    rectangle_rms_m: float


def reconstruct(stereo, detections, base_from_tip, marker_rotation_deg, expected_holes=None):
    if detections[0].tag_id != detections[1].tag_id:
        raise ValueError('Detected different ArUco IDs in the two eyes.')
    tag_pixels = np.array([camera.undistort(detection.tag)
                          for camera, detection in zip(stereo.cameras, detections)])
    tag_points, _ = stereo.triangulate(tag_pixels)
    left_from_tag = rigid_fit(TAG_CORNERS, tag_points)
    if np.max(np.linalg.norm(apply(left_from_tag, TAG_CORNERS) - tag_points, axis=1)) > 0.002:
        raise ValueError('Stereo ArUco corners do not fit the 18 mm marker.')
    reference = left_from_tag[:3, :3] @ Rotation.from_euler(
        'z', marker_rotation_deg + 180, degrees=True,
    ).as_matrix()

    ellipses = [[normalized_ellipse(camera, contour) for contour in detection.circles]
                for camera, detection in zip(stereo.cameras, detections)]
    left, right = np.array([[ellipse[0] for ellipse in eye] for eye in ellipses])
    hull = cv2.convexHull(left.astype(np.float32), returnPoints=False).ravel()
    if len(hull) != 4:
        raise ValueError('The left image circle centers do not form a convex quadrilateral.')
    matches = []
    for right_order in permutations(range(4)):
        try:
            points, stereo_rms = stereo.triangulate(np.stack((left[hull], right[list(right_order)])))
            holes, order, pose, rms = rectangle_candidates(points, reference)
        except ValueError:
            continue
        if expected_holes is None or holes == expected_holes:
            score = (rms / 0.002)**2 + (stereo_rms / MAX_STEREO_ERROR_PX)**2
            matches.append((score, holes, hull[order], np.array(right_order)[order], pose))
    if not matches:
        raise ValueError('Could not match a valid circle rectangle between the two eyes.')
    _, holes, left_order, right_order, pose = min(matches, key=lambda match: match[0])

    normal = pose[:3, 2]
    normals = (normal, stereo.right_from_left[:3, :3] @ normal)
    centers = np.array([
        [projected_circle_center(eye[i], normal) for i in order]
        for eye, order, normal in zip(ellipses, (left_order, right_order), normals)
    ])
    points, stereo_rms = stereo.triangulate(centers)
    model = rectangle(holes)
    left_from_plane = rigid_fit(model, points)
    rms = np.sqrt(np.mean(np.sum((apply(left_from_plane, model) - points)**2, axis=1)))
    base_from_left = base_from_tip @ stereo.tip_from_left
    return Observation(holes, base_from_left, base_from_left @ left_from_plane,
                       left_from_tag, centers, stereo_rms, float(rms))


def estimate(stereo, samples, offset_mm, marker_height_mm):
    """Fit a common board pose, accounting for stereo pixel errors across views."""
    holes, count = Counter(sample.holes for sample in samples).most_common(1)[0]
    if count < max(3, len(samples) // 2 + 1):
        raise ValueError('Samples disagree on the circle rectangle dimensions.')
    indices = np.array([i for i, sample in enumerate(samples) if sample.holes == holes])
    poses = np.array([samples[i].base_from_circle_plane for i in indices])
    origins = poses[:, :3, 3]
    rotations = poses[:, :3, :3]
    distances = np.linalg.norm(origins[:, None] - origins, axis=2)
    traces = np.einsum('ijk,ljk->il', rotations, rotations)
    angles = np.arccos(np.clip((traces - 1) / 2, -1, 1))
    # Select the pose with the most neighbors before the pixel fit.
    compatible = (distances <= 0.005) & (angles <= np.deg2rad(5))
    anchor = int(np.argmax(compatible.sum(axis=1)))
    inliers = indices[compatible[anchor]]
    if len(inliers) < max(3, len(samples) // 2 + 1):
        raise ValueError('Fewer than a majority of samples agree within 5 mm and 5 degrees.')
    initial = poses[anchor]
    model = rectangle(holes)
    camera_from_base = [np.linalg.inv(samples[i].base_from_left) for i in inliers]
    observed = np.array([samples[i].normalized_centers for i in inliers])

    def residual(parameters):
        pose = transform(Rotation.from_rotvec(parameters[:3]).as_matrix(), parameters[3:])
        base_points = apply(pose, model)
        projected = np.array([stereo.project(apply(camera, base_points))[0]
                              for camera in camera_from_base])
        return ((projected - observed) * stereo.focal[:, None]).ravel()

    start = np.r_[Rotation.from_matrix(initial[:3, :3]).as_rotvec(), initial[:3, 3]]
    solution = least_squares(residual, start, loss='soft_l1', f_scale=2.0)
    if not solution.success:
        raise ValueError(f'Board pose fit failed: {solution.message}')
    rotation = Rotation.from_rotvec(solution.x[:3]).as_matrix()
    circle_origin = solution.x[3:]
    if any(np.any(stereo.project(apply(camera, model @ rotation.T + circle_origin))[1] <= 0)
           for camera in camera_from_base):
        raise ValueError('The fitted board lies behind a camera.')
    board_origin = circle_origin + rotation @ (np.array([*offset_mm, -marker_height_mm]) / 1000)
    rms_px = np.sqrt(np.mean(np.sum(solution.fun.reshape(-1, 2)**2, axis=1)))
    return transform(rotation, board_origin), transform(rotation, circle_origin), {
        'rectangle_intervals_xy': list(holes),
        'inlier_samples': (inliers + 1).tolist(),
        'reprojection_rms_px': float(rms_px),
    }
