"""Detect an ArUco tag, optionally with the four legacy concentric rings."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class BoardDetection:
    tag_id: int
    tag: np.ndarray
    # Inner white borders, used to recover the circle centers under perspective.
    circles: tuple[np.ndarray, ...]


class BoardDetector:
    def __init__(self, dictionary, marker_id=None):
        if not hasattr(cv2, 'aruco'):
            raise RuntimeError('OpenCV must include the ArUco module.')
        aruco = cv2.aruco
        code = getattr(aruco, dictionary, None)
        if code is None or not dictionary.startswith('DICT_'):
            raise ValueError(f'Unknown OpenCV ArUco dictionary {dictionary}.')
        get_dictionary = getattr(aruco, 'getPredefinedDictionary', None) or aruco.Dictionary_get
        try:
            self.dictionary = get_dictionary(code)
        except cv2.error as error:
            raise ValueError(f'Invalid OpenCV ArUco dictionary {dictionary}.') from error
        ids = (marker_id,) if marker_id is not None else range(10, 16)
        self.ids = set(ids)
        if not all(0 <= i < len(self.dictionary.bytesList) for i in self.ids):
            raise ValueError(f'{dictionary} does not contain the requested marker IDs.')
        parameters = getattr(aruco, 'DetectorParameters_create', None) or aruco.DetectorParameters
        self.parameters = parameters()
        self.parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        self.detector = (aruco.ArucoDetector(self.dictionary, self.parameters)
                         if hasattr(aruco, 'ArucoDetector') else None)

    def detect(self, data, size, *, with_rings=True):
        gray = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise ValueError('Could not decode the compressed image.')
        if gray.shape[::-1] != size:
            raise ValueError(f'Image size {gray.shape[::-1]} differs from CameraInfo size {size}.')
        if self.detector is None:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.parameters,
            )
        else:
            corners, ids, _ = self.detector.detectMarkers(gray)
        matches = [(int(i), corner.reshape(4, 2)) for i, corner in
                   zip(ids.ravel(), corners) if i in self.ids] if ids is not None else []
        if len(matches) != 1:
            raise ValueError(f'Expected one ArUco tag from {sorted(self.ids)}, found {len(matches)}.')
        tag_id, tag = matches[0]
        if not with_rings:
            return BoardDetection(tag_id, tag, ())
        return BoardDetection(tag_id, tag, detect_circles(gray, tag))


def ellipse_fit(contour):
    if len(contour) < 5:
        return None
    center, axes, angle = cv2.fitEllipse(contour)
    if min(axes) < 4 or max(axes) > 5 * min(axes):
        return None
    area = np.pi * axes[0] * axes[1] / 4
    if not 0.80 < cv2.contourArea(contour) / area < 1.15:
        return None
    return np.asarray(center), np.asarray(axes), np.deg2rad(angle)


def ring_contrast(gray, center, axes, angle, inner_ratio):
    directions = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    ellipse = np.column_stack((np.cos(directions), np.sin(directions))) * axes / 2
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    scales = np.array([inner_ratio / 2, (1 + inner_ratio) / 2, 1.12])
    rings = np.rint(center + scales[:, None, None] * (ellipse @ rotation.T)).astype(int)
    x, y = rings.transpose(2, 0, 1)
    h, w = gray.shape
    if x.min() < 0 or x.max() >= w or y.min() < 0 or y.max() >= h:
        return 0.0
    inside, band, outside = np.median(gray[y, x], axis=1)
    return min(inside, outside) - band


def ring_contours(gray, mask, tag, tag_size):
    contours, hierarchy = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)
    if hierarchy is None:
        return []
    rings = []
    for contour, (_, _, _, parent_index) in zip(contours, hierarchy[0]):
        if parent_index < 0 or not 0.01 < cv2.contourArea(contour) / tag_size**2 < 0.45:
            continue
        inner = ellipse_fit(contour)
        outer = ellipse_fit(contours[parent_index])
        if inner is None or outer is None:
            continue
        center, axes, angle = outer
        ratios = inner[1] / axes
        if (not 0.38 < ratios.min() <= ratios.max() < 0.87 or np.ptp(ratios) > 0.18
                or np.linalg.norm(inner[0] - center) > 0.16 * min(axes)
                or cv2.pointPolygonTest(tag, tuple(center), True) > -0.10 * tag_size):
            continue
        contrast = ring_contrast(gray, center, axes, angle, ratios.mean())
        if contrast >= 18:
            rings.append((inner[0], min(inner[1]), contrast, contour.reshape(-1, 2)))
    return rings


def detect_circles(gray, tag):
    area = abs(cv2.contourArea(tag))
    size = np.sqrt(area)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    _, global_mask = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    candidates = ring_contours(blurred, global_mask, tag, size)
    if len(candidates) != 4:
        block = max(15, int(size) | 1)
        local_mask = cv2.adaptiveThreshold(
            blurred, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, block, 5,
        )
        candidates.extend(ring_contours(blurred, local_mask, tag, size))

    circles = []
    for candidate in sorted(candidates, key=lambda ring: ring[2], reverse=True):
        center, diameter, _, _ = candidate
        if all(np.linalg.norm(center - other[0]) > 0.25 * min(diameter, other[1])
               for other in circles):
            circles.append(candidate)
    if len(circles) != 4:
        raise ValueError(f'Expected four painted rings, found {len(circles)}.')
    return tuple(np.ascontiguousarray(ring[3], dtype=np.float64) for ring in circles)
