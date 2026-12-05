# Dataset decision for the Jazzy integration

Selected on 2026-12-04: **RTK-SLAM, Construction Hall Sequence 2**, using the
published ROS 2 version. This is an integration target, not a validated ros_sfm
sample yet. Start with a short excerpt for iteration and retain the full sequence
for evaluation. A cropped excerpt must retain LiDAR/IMU initialization and static
calibration; arbitrary cropping can invalidate an otherwise working SLAM setup.

## Why this sequence

The [dataset publisher](https://isprs.org/resources/datasets/benchmarks/RTK-SLAM/default.aspx)
provides synchronized camera, Livox MID-360 LiDAR, IMU and RTK observations,
calibration and ROS 2 downloads. Construction Hall 2 lasts 9 min 59 s, covers
0.39 km, and has 16 surveyed checkpoints. Its mixed outdoor/indoor setting is
useful for checking mapping through GNSS loss.

[Ryohei's project](https://github.com/rsasaki0109/lidar_slam/blob/develop/README.md)
explicitly supports Jazzy/Ubuntu 24.04. Its
[benchmark documentation](https://github.com/rsasaki0109/lidar_slam/blob/develop/docs/benchmarking.md#release-gate-accuracy-snapshot)
already includes Construction Hall 2 with RKO-LIO and graph-based SLAM. This
provides a concrete upstream integration path. It does not establish that our
semantic mapper works with the recording; that needs an end-to-end run.

## Depth is the important adaptation

The documented sensor suite has a camera, LiDAR, IMU and GNSS, not an RGB-D camera.
The initial semantic map will use **sparse LiDAR depth projected into the camera**.
It must not be described as measured dense RGB-D or predicted model depth.

The dataset adapter still needs to:

1. Inspect the downloaded bag's actual message types, timestamps and frame names.
   Decode the published Livox representation using the exact supported driver/profile.
2. Rectify camera images from the supplied distortion calibration and publish matching
   `CameraInfo.P` and an optical frame. Decompress camera messages if required.
3. Transform motion-compensated LiDAR observations into that optical frame at each
   image time. Use a nearest-surface z-buffer; write camera-axis Z in metres,
   leave holes invalid, and keep the RGB dimensions and timestamp.
4. Publish the body-to-camera calibration as static TF. Verify its direction with a
   point overlay before mapping. Do not use the current project's old fixed axis swap.
5. Supply timestamped poses from the chosen upstream trajectory, with the tracked
   frame and camera lever arm applied. For optimized-pose comparisons, replay the
   complete corrected trajectory into a fresh map rather than assuming live
   odometry revises points already fused.
6. Pin the upstream source revision and dataset checksums, document attribution,
   then qualify both full-sequence and short-demo runs in the same Jazzy container.

The publisher says its released camera timestamps already compensate a -20.6 ms
camera trigger delay. Do not blindly apply that offset a second time.

Keep geometry/depth/segmentation settings identical when comparing trajectories.
Later, predicted-depth experiments can replace the depth source with all other
inputs fixed. Projected LiDAR used as mapping input cannot also be treated as an
independent held-out geometry reference.

## Metrics and reference limitations

Use the publisher's checkpoint protocol and calibration. These are sparse surveyed
positions, not a dense six-degree-of-freedom reference trajectory. Account for
checkpoint timestamps and sensor lever arms. Absolute georeferenced error requires
an explicitly georeferenced estimate; report any alignment used for a local SLAM
trajectory. Do not interpolate sparse checkpoints into invented dense ground truth.
If GNSS is fused into the estimate, do not use the same GNSS observations as an
independent accuracy reference.

No per-pixel semantic ground truth is established for this choice. Runtime, input
coverage, checkpoint position errors and map consistency can be evaluated; semantic
IoU requires suitable independent annotations.

## Alternatives considered

| Dataset | Advantage | Reason it is not the first integration target |
| --- | --- | --- |
| [KITTI Raw](https://www.cvlibs.net/datasets/kitti/raw_data.php) | Color stereo, Velodyne, GPS/IMU, calibration | Needs depth generation and bag conversion; synchronized exports require care with IMU timing/scan deskew |
| [Multi-RGB-D/Inertial](https://github.com/seungsang07/multi-rgbd-inertial-dataset) | Real D455 RGB-D, Ouster-64, IMU; short indoor recordings | Promising direct RGB-D option, but actual downloadable LiDAR inputs and upstream profile need inspection; published reference trajectories come from LiDAR-inertial SLAM |

The multi-RGB-D `indoor` sequence is a useful second candidate if dense measured
depth becomes the primary requirement. RTK-SLAM is selected here because upstream
already exercises this specific sequence and supplies a stronger independent
position reference.
