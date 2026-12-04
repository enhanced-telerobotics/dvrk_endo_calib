"""ROS entry point for the ECM-to-breadboard calibration."""

import argparse
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import cv2
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from dvrk_utils.endoscope import BASE_FRAME, EYES, TIP_RPY_DEG

from .board_collection import BOARD_FRAME, BoardCollector, center_transform_path, save_sample
from .board_detection import BoardDetector
from .board_estimation import estimate, reconstruct
from .image_collect import UnusableCapture, write_yaml
from .workspace import Workspace, config_dir, latest_workspace, positive_float, timestamp


def arguments():
    parser = argparse.ArgumentParser(description='Calibrate the breadboard pose in ECM_base.')
    parser.add_argument('--workspace', type=Path, help='Workspace JSON (default: latest saved)')
    parser.add_argument('--output-dir', type=Path, default=config_dir() / 'board_calibrations',
                        help='Parent directory for timestamped calibration runs')
    parser.add_argument('-n', '--count', type=int, default=10, help='Valid samples to collect')
    parser.add_argument('--max-attempts', type=int, help='Motion attempts (default: 3 times count)')
    parser.add_argument('--offset-mm', type=float, nargs=2, default=(0.0, 0.0), metavar=('X', 'Y'),
                        help='Board center minus circle cross center, along board axes in mm')
    parser.add_argument('--marker-height-mm', type=float, default=4.0,
                        help='Painted circle height above the breadboard surface (default: 4)')
    parser.add_argument('--rectangle-holes', type=int, nargs=2, metavar=('X', 'Y'),
                        help='Circle spacing in 25 mm hole intervals (default: infer from stereo)')
    parser.add_argument('--dictionary', default='DICT_4X4_50', help='OpenCV ArUco dictionary')
    parser.add_argument('--marker-id', type=int, help='Expected tag ID (default: any from 10–15)')
    parser.add_argument('--marker-rotation-deg', type=int, default=90, choices=(0, 90, 180, 270),
                        help='Printed ArUco clockwise rotation on the upright holder (default: 90)')
    parser.add_argument('--tip-rpy-deg', type=float, nargs=3, default=TIP_RPY_DEG,
                        metavar=('ROLL', 'PITCH', 'YAW'),
                        help='Left optical axes in the measured ECM tip frame (default: 0 0 180)')
    parser.add_argument('--base-frame', default=BASE_FRAME, help='Expected measured_cp parent frame')
    parser.add_argument('--pose-topic',
                        help='PoseStamped topic (default: <arm>/local/measured_cp for ECM_base, '
                             '<arm>/measured_cp for other frames)')
    parser.add_argument('--settle', type=positive_float, default=1.0, help='Settling time in seconds')
    parser.add_argument('--max-skew', type=positive_float, default=0.02,
                        help='Maximum timestamp skew between eyes in seconds')
    parser.add_argument('--max-pose-skew', type=positive_float, default=0.05,
                        help='Maximum timestamp skew from either eye to measured_cp in seconds')
    parser.add_argument('--timeout', type=positive_float, default=20.0,
                        help='Timeout per connection, motion or capture in seconds')
    args = parser.parse_args(remove_ros_args()[1:])
    args.base_frame = args.base_frame.lstrip('/')
    if not args.base_frame or '/' in args.base_frame or '_T_' in args.base_frame:
        parser.error('--base-frame must be a single frame name')
    if args.count < 3 or (args.max_attempts is not None and args.max_attempts < args.count):
        parser.error('--count must be at least 3 and --max-attempts must be at least --count')
    if args.rectangle_holes and not args.rectangle_holes[0] > args.rectangle_holes[1] >= 1:
        parser.error('--rectangle-holes must give the larger X interval count first')
    if not all(math.isfinite(x) for x in (*args.offset_mm, *args.tip_rpy_deg, args.marker_height_mm)):
        parser.error('offset, tip angles and marker height must be finite')
    if args.marker_height_mm < 0 or args.settle >= args.timeout:
        parser.error('marker height must be nonnegative and timeout must exceed settling time')
    return args


def save_static_transform(path, matrix):
    path.parent.mkdir(parents=True, exist_ok=True)
    # Keep the previous file readable until the replacement is complete.
    with TemporaryDirectory(prefix='.breadboard-', dir=path.parent) as directory:
        staged = Path(directory) / path.name
        np.save(staged, matrix)
        staged.replace(path)


def collect(args, node, detector, workspace_path, targets, output):
    logger = node.get_logger()
    logger.info(f'Using ECM waypoints from {workspace_path}. Waiting for stereo and ECM feedback.')
    stereo = node.connect_stereo(args.timeout, args.tip_rpy_deg)
    output.mkdir(parents=True)
    write_yaml(output / 'run.yaml', {
        'workspace': str(workspace_path),
        'pose_topic': node.pose_subscription.topic_name,
        'parent_frame': args.base_frame,
        'child_frame': BOARD_FRAME,
        'image_topics': {eye: node.cameras[eye].topic_name for eye in EYES},
        'camera_info_topics': {eye: node.info_subscriptions[eye].topic_name for eye in EYES},
        'requested_samples': args.count,
        'offset_mm_xy': list(args.offset_mm),
        'circle_height_mm': args.marker_height_mm,
        'aruco_dictionary': args.dictionary,
        'marker_rotation_deg': args.marker_rotation_deg,
        'stereo_baseline_m': float(stereo.baseline_m),
        'right_optical_T_left_optical': stereo.right_from_left.tolist(),
        'tip_T_left_optical': stereo.tip_from_left.tolist(),
    })
    logger.info(f'Saving stereo samples and calibration to {output}.')
    samples = []
    expected_holes = tuple(args.rectangle_holes) if args.rectangle_holes else None
    for attempt, target in enumerate(targets, start=1):
        logger.info(f'Attempt {attempt}/{len(targets)} ({len(samples)}/{args.count} samples).')
        if not node.move_and_settle(target, args.settle, args.timeout):
            continue
        try:
            pair, base_from_tip, metadata = node.capture_sample(target, args.timeout)
            detections = [detector.detect(image.data, camera.size)
                          for image, camera in zip(pair, stereo.cameras)]
            sample = reconstruct(stereo, detections, base_from_tip,
                                 args.marker_rotation_deg, expected_holes)
        except (TimeoutError, UnusableCapture, ValueError, cv2.error) as error:
            logger.warning(f'Skipped attempt {attempt}. {error}')
            continue
        save_sample(output, len(samples) + 1, pair, {
            **metadata,
            'base_T_tip': base_from_tip.tolist(),
            'base_T_left_optical': sample.base_from_left.tolist(),
            'left_optical_T_aruco': sample.left_from_tag.tolist(),
            'base_T_circle_plane': sample.base_from_circle_plane.tolist(),
            'aruco_id': detections[0].tag_id,
            'rectangle_intervals_xy': list(sample.holes),
            'circle_centers_normalized_xy': dict(zip(EYES, sample.normalized_centers.tolist())),
            'stereo_rms_px': sample.stereo_rms_px,
            'rectangle_rms_mm': sample.rectangle_rms_m * 1000,
        })
        samples.append(sample)
        if len(samples) == args.count:
            break
    if len(samples) < 3:
        raise ValueError(f'Collected only {len(samples)} valid samples. The fit needs at least 3.')
    board, circle_plane, diagnostics = estimate(stereo, samples, args.offset_mm, args.marker_height_mm)
    path = center_transform_path(args.base_frame)
    result_path = output / 'result.yaml'
    write_yaml(result_path, {
        'parent_frame': args.base_frame,
        'child_frame': BOARD_FRAME,
        'translation_units': 'meters',
        'base_T_board': board.tolist(),
        'base_T_circle_plane': circle_plane.tolist(),
        'collected_samples': len(samples),
        **diagnostics,
    })
    try:
        save_static_transform(path, board)
    except OSError as error:
        raise OSError(f'Fit saved to {result_path}. Could not install {path}: {error}') from error
    count = len(diagnostics['inlier_samples'])
    print(f'Saved {path} using {count}/{len(samples)} samples. '
          f'Reprojection RMS {diagnostics["reprojection_rms_px"]:.2f} px.')
    if len(samples) < args.count:
        print(f'Reached the attempt limit with {len(samples)}/{args.count} requested samples.',
              file=sys.stderr)
        return 1
    return 0


def main():
    args = arguments()
    try:
        detector = BoardDetector(args.dictionary, args.marker_id)
        workspace_path = (args.workspace or latest_workspace()).expanduser().resolve()
        workspace = Workspace.load(workspace_path)
        targets = workspace.targets(args.max_attempts or 3 * args.count)
        output = args.output_dir.expanduser().resolve() / timestamp()
    except (OSError, RuntimeError, ValueError) as error:
        print(error, file=sys.stderr)
        return 1

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        pose_suffix = 'local/measured_cp' if args.base_frame == BASE_FRAME else 'measured_cp'
        node = BoardCollector(workspace, args.max_skew, args.max_pose_skew, args.base_frame,
                              args.pose_topic or f'{workspace.arm}/{pose_suffix}')
        return collect(args, node, detector, workspace_path, targets, output)
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, ValueError, np.linalg.LinAlgError) as error:
        print(f'Board calibration stopped: {error}', file=sys.stderr)
        return 1
    finally:
        try:
            if node is not None:
                try:
                    node.stop_pending_move()
                finally:
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()
