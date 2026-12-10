# dvrk_endo_calib

ROS 2 tools for recording ECM waypoints, collecting stereo endoscope images, and calibrating a breadboard in the ECM base frame.

## Build

Source your ROS 2 and dVRK workspaces so `crtk_msgs` is available. Install the package dependencies with rosdep, then build and source this package from your ROS 2 workspace root.

```bash
colcon build --packages-select dvrk_utils dvrk_endo_calib
source install/setup.bash
```

## Record a workspace

```bash
ros2 run dvrk_endo_calib workspace_collect
```

Hand-guide the ECM with the calibration target visible in both views. Press Ctrl+C to save. The recorder subscribes to `/ECM/measured_js`, skips nearby repeats, and saves timestamped JSON under `~/.config/dvrk_endo_calib/`. Use `--arm /namespace/ECM` or `--rate 5` to change the arm or sampling rate. Calibration commands also discover waypoint files saved under the interim `dvrk_utils` configuration directory.

## Collect stereo pairs

```bash
ros2 run dvrk_endo_calib image_collect                  # 100 valid stereo pairs
ros2 run dvrk_endo_calib image_collect --count 25
ros2 run dvrk_endo_calib image_collect --checkerboard 12 9 --square-size-mm 10
```

Start the dVRK ROS bridge and stereo publishers, then home and enable the ECM and release the clutch. Use a clear workspace for direct moves between recorded points. The collector loads the newest workspace, shuffles its recorded joint targets, and reshuffles when another pass is needed.

Each `/ECM/move_jp` command must finish and the measured joints must stay within the target tolerances during settling. The tolerances are 0.005 rad for yaw and pitch, 1 mm for insertion, and 0.02 rad for roll. The collector then waits for fresh compressed images from `/stereo_source/left/camera/image_raw/compressed` and `/stereo_source/right/camera/image_raw/compressed`. Both publishers must stamp images in the collector's ROS clock domain. Defaults are `--settle 1.0`, `--max-skew 0.02`, and `--timeout 20`, in seconds.

On a motion timeout, the collector reports the controller state and joint errors. It skips the pose and continues after a confirmed busy-to-idle transition with fresh joint feedback. If the move is interrupted or the arm's motion status cannot be confirmed, the collector requests `/ECM/hold` and stops the run.

Pass the printed square counts as `--checkerboard COLS ROWS` and the side length of one square as `--square-size-mm`. The defaults are 12 columns by 9 rows of squares and a 5 mm side length. The collector converts the square counts to 11 columns by 8 rows of inner corners for OpenCV. Both frames must show the full inner-corner grid for the pair to be saved. A failed detection or stereo capture timeout skips that pose and collection continues.

`--count` specifies the number of valid pairs to save. The collector tries up to 1.5 times that many poses, rounded down to a whole attempt. If it reaches the limit before collecting the requested count, it keeps the saved pairs and exits with an error.

Each run is saved to `~/.config/dvrk_endo_calib/captures/<timestamp>/` by default. Give MATLAB that run's `left/` and `right/` folders. Images have matching sequential numbers across the two folders. The collector writes `run.yaml` at the start with the initial measured ECM pose, the source workspace, the checkerboard dimensions, and the collection settings. Use `--workspace` to select a saved workspace or `--output-dir` to change the capture parent directory.

## Calibrate in MATLAB and export stereo calibration

In MATLAB with the Computer Vision Toolbox, run these commands from this repository after capture finishes.

```matlab
addpath('matlab');
runDir = open_stereo_calibrator();
```

This opens a new Stereo Camera Calibrator session with both image folders from the latest run and reads the square size from `run.yaml`. Use `open_stereo_calibrator("/path/to/run")` for another run, or pass the square size in millimeters as a second argument. To resume a saved GUI session, call `stereoCameraCalibrator("/path/to/session.mat")`.

For the 60° endoscope, start with these Camera Model options.

- **Radial Distortion — 2 Coefficients.** If distortion remains near the edges, try 3. Keep the third coefficient if it improves rectification on checkerboard pairs held out from calibration.
- **Skew — unchecked.** `save2yaml` uses `stereoParametersToOpenCV`, which rejects nonzero skew.
- **Tangential Distortion — checked.** MATLAB estimates `p1` and `p2`, which the ROS export supports.

Calibrate in the app, review the reprojection errors, and remove outliers as needed. Click **Show Rectified Images** and check that matching checkerboard corners land on the same rows in both views, especially near the edges. Export `stereoParams` to the MATLAB workspace and run the exporter.

```matlab
save2yaml(stereoParams, runDir);
```

The exporter writes three files into `runDir`.

- `left.yaml` and `right.yaml` contain the ROS `CameraInfo` fields `D`, `K`, `R`, and `P`, with projection translations in meters. Pass `LeftName` and `RightName` to override the default camera names.
- `stereo_calibration.yaml` is the combined OpenCV-format file for upstream `dvrk_data stereo_rectify`. It contains the same rectification geometry, with the baseline and translations in millimeters. Its `R` and `T` transform points from the unrectified left optical frame to the unrectified right optical frame.

All three files use the same rectified view, centered on the original image canvas.

## Calibrate the breadboard in ECM_base

Start the calibrated raw stereo publishers and the dVRK ROS bridge. Home and enable the ECM, release the clutch, and use waypoints with a clear path and all markers for your target visible in both eyes. Capture waypoints with `workspace_collect` or select an existing workspace with `--workspace`. Run the command for your target.

~~~bash
ros2 run dvrk_endo_calib board_calibrate        # One large ArUco marker
ros2 run dvrk_endo_calib board_calibrate_rings  # Four rings and one ArUco marker
~~~

Both commands accept `--offset-mm X Y` to shift `Center` from the target's default origin along the board axes and `--marker-height-mm` to set the marker face height above the breadboard surface. Use `--count` to change the number of valid samples and `--output-dir` to select where runs are saved.

Both commands shuffle the saved waypoints and collect ten valid samples by default. Each sample includes both compressed raw images, each eye's calibration, and a time-matched `/ECM/local/measured_cp` pose in `ECM_base`. Use `--pose-topic` to select another pose topic with the expected reference frame. The stereo calibration must include the baseline in the `CameraInfo` projection matrices. The measured ECM tip is the midpoint of the calibrated optical centers. The default optical-to-tip rotation is 180° about Z, converting the raw left camera's right/down/forward axes to the dVRK lens frame's left/up/forward axes. Use `--tip-rpy-deg ROLL PITCH YAW` for a different known rotation.

The fit updates `~/.ros/tf_static/ECM_base_T_Center.npy`. The matrix maps homogeneous `Center` coordinates to `ECM_base` in meters. By default, the samples and `result.yaml` are saved under `~/.config/dvrk_endo_calib/board_calibrations/<timestamp>/`. The YAML records the target, transform, sample indices, and reprojection RMS. The four-ring fit also records the fitted rectangle size.

Start or restart the static publisher after calibration so it loads the updated transform as `ECM_base` → `Center`.

~~~bash
ros2 launch dvrk_utils static_publisher.launch.py
~~~

### One large ArUco marker

Use one printed **48 mm** (black-frame side) **ID 14** tag from `DICT_4X4_50`. Seat its four pins on the 25 mm hole grid with the base flat. Viewed from above with the notch at the bottom, +X points left, +Y points toward the notch, and +Z points out of the board. The default `Center` origin is the middle mounting hole at the breadboard surface, 4.20 mm below the marker face. The fit uses the tag's four corners in both eyes across multiple ECM views. Pass `--marker-side-mm` to use a measured black-frame side.

![Single ArUco mounting holes, center hole, +X/+Y axes, and example offset](docs/center-offset.png)

For a target hole one grid step to the left and two steps away from the notch, use `--offset-mm 25 -50`. Count from the hole directly below the tag center.

### Four rings and one ArUco

Place the four concentric ring markers at the corners of a rectangle on the 25 mm grid and mount the 18 mm ArUco tag 90° clockwise in its upright holder. The four ring centers define the X and Y axes along the long and short edges, and the ArUco establishes their signs. Pass `--rectangle-holes 3 2` for a 75 × 50 mm rectangle or omit it to infer the spacing from stereo.

![Four-ring target layout with ArUco, diagonal origin, and an example offset](docs/four-ring-offset.png)

Measure the offset from the intersection of the rectangle's diagonals to the desired hole. With the 75 × 50 mm layout, that intersection lies between holes along X. For the hole shown above, use `--offset-mm 37.5 -50`. The 4 mm default marker height moves the origin down to the breadboard surface.
