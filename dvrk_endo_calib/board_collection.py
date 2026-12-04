"""Collect settled stereo images with calibration and synchronized dVRK poses."""

from collections import deque
from pathlib import Path
from tempfile import TemporaryDirectory

from geometry_msgs.msg import PoseStamped
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo

from dvrk_utils.endoscope import BASE_FRAME, CAMERA_INFO_TOPICS, EYES, Camera, Stereo, pose_transform

from .image_collect import ImageCollector, image_extension, write_yaml
from .workspace import stamp_ns


BOARD_FRAME = 'Center'


def center_transform_path(base_frame=BASE_FRAME):
    return Path.home() / '.ros' / 'tf_static' / f'{base_frame}_T_{BOARD_FRAME}.npy'


def camera_info_data(message):
    return {
        'stamp_ns': stamp_ns(message.header),
        'frame_id': message.header.frame_id,
        'width': message.width,
        'height': message.height,
        'distortion_model': message.distortion_model,
        'K': np.asarray(message.k).tolist(),
        'D': np.asarray(message.d).tolist(),
        'R': np.asarray(message.r).tolist(),
        'P': np.asarray(message.p).tolist(),
        'binning_xy': [message.binning_x, message.binning_y],
        'roi': [message.roi.x_offset, message.roi.y_offset,
                message.roi.width, message.roi.height, message.roi.do_rectify],
    }


class BoardCollector(ImageCollector):
    capture_timeout_message = ('No fresh timestamp-matched stereo pair and ECM measured_cp '
                               'after the ECM settled.')

    def __init__(self, workspace, max_skew, max_pose_skew, base_frame, pose_topic):
        super().__init__(workspace, max_skew, node_name='board_calibrate')
        self.base_frame = base_frame
        self.max_pose_skew_ns = round(max_pose_skew * 1e9)
        self.poses = deque(maxlen=256)
        self.info = {}
        self.pose_subscription = self.create_subscription(
            PoseStamped, pose_topic, self.on_pose, qos_profile_sensor_data,
        )
        self.info_subscriptions = {
            eye: self.create_subscription(
                CameraInfo, topic, lambda msg, eye=eye: self.info.update({eye: msg}),
                qos_profile_sensor_data,
            )
            for eye, topic in CAMERA_INFO_TOPICS.items()
        }

    def on_pose(self, message):
        if stamp_ns(message.header) > 0:
            self.poses.append(message)

    def connect_stereo(self, timeout, tip_rpy_deg):
        self.connect(timeout)
        self.wait_until(
            lambda: len(self.info) == len(EYES) and self.poses, timeout,
            f'No CameraInfo from both eyes or no stamped feedback on {self.pose_subscription.topic_name}.',
        )
        pose_transform(self.poses[-1], self.base_frame)
        self.calibration = tuple(Camera.from_info(self.info[eye]) for eye in EYES)
        return Stereo(*self.calibration, tip_rpy_deg)

    def synchronized_pose(self):
        if self.pair is None:
            return None
        stamps = [stamp_ns(image.header) for image in self.pair]
        pose = min(
            (pose for pose in self.poses if stamp_ns(pose.header) > self.capture_after_ns),
            key=lambda pose: abs(2 * stamp_ns(pose.header) - sum(stamps)), default=None,
        )
        if pose is None or max(abs(stamp_ns(pose.header) - stamp)
                               for stamp in stamps) > self.max_pose_skew_ns:
            return None
        return pose

    def capture_ready(self):
        return self.synchronized_pose() is not None

    def capture_sample(self, target, timeout):
        pair = self.capture(target, timeout)
        pose = self.synchronized_pose()
        infos = tuple(self.info[eye] for eye in EYES)
        for calibration, info in zip(self.calibration, infos):
            camera = Camera.from_info(info)
            if camera.size != calibration.size or any(
                not np.array_equal(getattr(camera, field), getattr(calibration, field))
                for field in ('k', 'd', 'r', 'p')
            ):
                raise RuntimeError('Stereo camera calibration changed during collection.')
        return pair, pose_transform(pose, self.base_frame), {
            'image_stamps_ns': dict(zip(EYES, (stamp_ns(image.header) for image in pair))),
            'measured_cp_stamp_ns': stamp_ns(pose.header),
            'camera_info': dict(zip(EYES, map(camera_info_data, infos))),
        }


def save_sample(output, index, pair, metadata):
    # Publish the pair and its timestamps/calibration together.
    with TemporaryDirectory(prefix='.sample-', dir=output) as directory:
        staged = Path(directory) / 'sample'
        staged.mkdir()
        for eye, image in zip(EYES, pair):
            (staged / (eye + image_extension(image))).write_bytes(bytes(image.data))
        write_yaml(staged / 'sample.yaml', metadata)
        staged.rename(output / f'{index:04d}')
