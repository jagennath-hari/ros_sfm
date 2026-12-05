# Dataset decision for the Jazzy integration

Selected on 2026-12-04: **RTK-SLAM, Construction Hall Sequence 2**, using the
published ROS 2 version. `./run.sh` downloads and runs the complete sequence;
the new live integration still needs its first end-to-end build and run. A
cropped excerpt must retain LiDAR/IMU initialization and static calibration;
arbitrary cropping can invalidate an otherwise working SLAM setup.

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

## Reproducible inputs

The launcher initializes [Ryohei's source](https://github.com/rsasaki0109/lidar_slam/tree/3175cbddcad86cf5fd68dc8d6c7b5415620eaf53)
as `external/lidar_slam`, a Git submodule pinned to
`3175cbddcad86cf5fd68dc8d6c7b5415620eaf53`. Its RKO-LIO and NDT submodules are
also initialized at their recorded commits. `Dockerfile.slam` builds the online
RKO-LIO and graph SLAM components without changing the upstream checkout.

Dataset source: [Willyzw/rtk-slam-dataset on Hugging Face](https://huggingface.co/datasets/Willyzw/rtk-slam-dataset/tree/87619d2da3f345109b9a2b0d3a192a8596b4d2d3/ros2/construction_seq2),
revision `87619d2da3f345109b9a2b0d3a192a8596b4d2d3`.
Calibration source: [rtk-slam-eval/calib/calib.yaml](https://github.com/Willyzw/rtk-slam-eval/blob/f2921a58caf5a87c1f4f73b48c6f2a5e35f92924/calib/calib.yaml).
The recording is 10,656,112,640 bytes (10.7 GB). The default cache is
`data/rtk-slam-construction2`; `--data-dir` selects another location. Downloads
resume through `.part` files and move into place only after size and SHA-256
verification. Cached files are verified on each run. Dataset attribution is
written to `SOURCE.txt` in the cache.

| File | SHA-256 |
| --- | --- |
| `construction_seq2.db3` | `9e808703a57d7be6afa6a37abb8f5d65c6566f71f4864cd4c24cb01f6ab82af5` |
| `metadata.yaml` | `2cc6cb1e4a53b2d1c371499e489582b88737b1dbce79f01df4b6c811e43db8ff` |
| `calib.yaml` | `5122c12b6fff44cf6ebea2e41f9ad80e1d24b342dce3e6966e69f8ebf63bb9c7` |

RTK-SLAM is published by Wei Zhang, Vincent Ress, David Skuddis, Uwe Soergel and
Norbert Haala at the University of Stuttgart under CC BY 4.0. Dataset files stay
outside Docker build contexts and are mounted read-only at runtime.

The publisher's ROS 2 metadata advertises these standard-message streams:

| Topic | Type | Use |
| --- | --- | --- |
| `/camera/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | Rectified RGB |
| `/livox/points` | `sensor_msgs/msg/PointCloud2` | Online LiDAR-inertial odometry |
| `/livox/imu` | `sensor_msgs/msg/Imu` | Online LiDAR-inertial odometry |

Playback selects only these topics. The alternate custom Livox message and GNSS
are not needed for this baseline. A temporary playback view normalizes empty QoS
metadata for Jazzy and links the original database; verified source files remain
unchanged.

## Concurrent mapping and sparse depth

The documented sensor suite has a camera, LiDAR, IMU and GNSS, not an RGB-D camera.
The initial semantic map will use **sparse LiDAR depth projected into the camera**.
It must not be described as measured dense RGB-D or predicted model depth.

```mermaid
flowchart LR
    bag[ROS 2 bag] -->|LiDAR + IMU| rko[RKO-LIO component]
    rko -->|deskewed scans + odometry| graph[Graph SLAM component]
    rko -->|deskewed scans + odometry| adapter[LidarRgbd component]
    bag -->|compressed camera| adapter
    adapter -->|rectified RGB + sparse depth + pose| mapper[SemanticSfm component]
    tf[StaticTree calibration] --> adapter
    tf --> mapper
```

All components run in one `component_container_mt` with intra-process
communication enabled; the bag player is a separate process. Playback defaults
to 1×. Use `./run.sh --rate 0.5` if the host cannot keep up. Concurrency does not
guarantee real-time throughput on every machine; watch upstream drop warnings
and mapper processed-frame counts.

The adapter decodes and rectifies camera images to 800×600 from the supplied
pinhole/radtan calibration. Every second deskewed scan is projected into a recent
preceding image (maximum age 80 ms). The body pose is interpolated between
bracketing odometry poses, and scan coordinates are transformed to that image
time before a nearest-surface z-buffer produces depth in metres. The depth is
camera-axis Z, holes remain zero, and all mapper inputs share the image stamp.
This corrects rigid sensor motion; moving objects may still misalign.

The calibrated static TF tree uses the IMU as the tracked body. `T_cam_imu` is
inverted for `imu_link -> camera_optical`. The publisher's key `T_lidar_imu` is
explicitly documented in its YAML as **LiDAR -> IMU**, so it is used directly for
`imu_link -> lidar_link`: identity rotation and translation
`[-0.011, -0.023, 0.044]` metres. The same physical LiDAR lever arm is passed to
RKO-LIO and graph SLAM. This differs from upstream's approximate identity
benchmark setup; published upstream scores do not qualify this configuration.

Graph SLAM exports its optimized LiDAR map and submap trajectory. Semantic
mapping uses live `/rko_lio/odometry`; loop closures do not rebuild earlier
semantic points. The two pipelines do not require sequential runs. Comparing a
semantic map built from a final corrected trajectory will need a replay adapter
or map reintegration in a later change.

The publisher says its released camera timestamps already compensate a -20.6 ms
camera trigger delay. The demo therefore sets `camera_time_offset: 0`.

The first real-data run must verify the camera/LiDAR overlay and output
coverage before any accuracy or reproducibility claim. No trained segmentation
weights are bundled; without `--model` every mapped point has label 0.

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
