"""Estimate a fixed breadboard from the printed single ArUco target."""
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from dvrk_utils.endoscope import apply, transform

DEFAULT_TAG_ID = 14
DEFAULT_TAG_SIDE_MM = 48.0
DEFAULT_MARKER_HEIGHT_MM = 4.20


@dataclass
class TagObservation:
    base_from_left: np.ndarray
    left_from_tag: np.ndarray
    corners: np.ndarray
    stereo_rms_px: float


def tag_corners(side_mm):
    return side_mm / 2000 * np.array([
        [-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0],
    ])


def _parameters(matrix):
    return np.r_[Rotation.from_matrix(matrix[:3, :3]).as_rotvec(), matrix[:3, 3]]


def _pose(values):
    return transform(Rotation.from_rotvec(values[:3]).as_matrix(), values[3:])


def _residual(stereo, left_from_tag, model, observed):
    pixels, depth = stereo.project(apply(left_from_tag, model))
    if np.any(depth <= 0):
        return np.full(observed.size, 1e4)
    return ((pixels - observed) * stereo.focal[:, None]).ravel()


def _rms(residual):
    return float(np.sqrt(np.mean(np.sum(residual.reshape(-1, 2)**2, axis=1))))


def reconstruct_tag(stereo, detections, base_from_tip, side_mm):
    if detections[0].tag_id != detections[1].tag_id:
        raise ValueError('Detected different ArUco IDs in the two eyes.')
    model = tag_corners(side_mm)
    observed = np.asarray([camera.undistort(detection.tag)
                           for camera, detection in zip(stereo.cameras, detections)])
    left_from_eyes = (np.eye(4), np.linalg.inv(stereo.right_from_left))
    seeds = []
    for pixels, left_from_eye in zip(observed, left_from_eyes):
        count, rotations, translations, _ = cv2.solvePnPGeneric(
            model, np.ascontiguousarray(pixels), np.eye(3), None,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
        if count:
            for rotation, translation in zip(rotations, translations):
                if np.all(np.isfinite(rotation)) and np.all(np.isfinite(translation)):
                    eye_from_tag = transform(
                        Rotation.from_rotvec(rotation.ravel()).as_matrix(), translation.ravel())
                    seeds.append(_parameters(left_from_eye @ eye_from_tag))

    def residual(values):
        return _residual(stereo, _pose(values), model, observed)

    fits = [least_squares(residual, seed, loss='soft_l1', f_scale=2.) for seed in seeds]
    valid = [fit for fit in fits if fit.success and np.max(np.abs(fit.fun)) < 1e4]
    if not valid:
        raise ValueError('No valid stereo pose for the single ArUco tag.')
    fit = min(valid, key=lambda candidate: candidate.cost)
    return TagObservation(base_from_tip @ stereo.tip_from_left, _pose(fit.x),
                          observed, _rms(fit.fun))


def estimate_tag(stereo, samples, side_mm, rotation_deg, offset_mm, height_mm):
    """Jointly fit one tag in ECM_base from raw stereo corners at multiple ECM poses."""
    if len(samples) < 3:
        raise ValueError('Single-tag calibration needs at least three samples.')
    model = tag_corners(side_mm)
    references = [(np.linalg.inv(sample.base_from_left), sample.corners) for sample in samples]

    def residual(values):
        base_from_tag = _pose(values)
        return np.concatenate([_residual(stereo, camera @ base_from_tag, model, observed)
                               for camera, observed in references])

    seeds = [_parameters(sample.base_from_left @ sample.left_from_tag) for sample in samples]
    # A good shared seed resolves the weakly observed tilt in individual views.
    starts = sorted(seeds, key=lambda seed: np.sum(np.hypot(2., residual(seed)) - 2))[:3]
    fits = [least_squares(residual, start, loss='soft_l1', f_scale=2., x_scale='jac')
            for start in starts]
    valid = [fit for fit in fits if fit.success and np.max(np.abs(fit.fun)) < 1e4]
    if not valid:
        raise ValueError('Could not fit a positive-depth ArUco pose across the ECM views.')
    fit = min(valid, key=lambda candidate: candidate.cost)
    base_from_tag = _pose(fit.x)
    # With the orientation notch at the bottom, board +X is left and +Y is down.
    tag_from_board_axes = Rotation.from_euler('z', rotation_deg+180., degrees=True).as_matrix()
    board_rotation = base_from_tag[:3, :3] @ tag_from_board_axes
    offset = np.array([*offset_mm, -height_mm])/1000
    board = transform(board_rotation, base_from_tag[:3, 3] + board_rotation @ offset)
    return board, base_from_tag, {
        'fitted_samples': list(range(1, len(samples)+1)),
        'reprojection_rms_px': _rms(fit.fun),
        'per_sample_reprojection_rms_px': [_rms(values) for values in np.split(fit.fun, len(samples))],
    }
