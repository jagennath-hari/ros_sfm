# Downloadable trials for the Jazzy integration

The default remains **RTK-SLAM, Construction Hall Sequence 2**, using the
published ROS 2 version. Four recordings are selectable:

| Trial | `--dataset` name | Recording | ROS 2 bag time | Bag download |
| --- | --- | --- | --- | ---: |
| `trial1` | `rtk-slam-construction2` | Construction Hall 2 | 09:59 | 10.7 GB |
| `trial2` | `rtk-slam-construction1` | Construction Hall 1 | 12:21 | 13.2 GB |
| `trial3` | `rtk-slam-stadtgarten2` | Stadtgarten 2 | 15:35 | 16.8 GB |
| `trial4` | `rtk-slam-stadtgarten1` | Stadtgarten 1 | 26:43 | 30.3 GB |

These are four sequences from one benchmark with a common calibrated rig, not
four independent sensor platforms. Construction Hall mixes outdoor and indoor
travel. Stadtgarten covers a park, vegetation, buildings and an underpass.
Bag times above come from the pinned ROS 2 metadata, rounded to seconds. The
publisher's overview lists 14:36 for Stadtgarten 2; its released ROS 2 bag spans
934.674 seconds (15:35), so the launcher reports that actual bag span.

```bash
./run.sh list-datasets
./run.sh trial2                   # build, download, launch the selected sequence
./run.sh trial3 --no-build        # reuse the updated image and cached engines
./run.sh trial4 --rate 0.5        # slower playback on a busy machine
```

Only the selected recording downloads. Default caches are `data/<dataset-name>`;
the existing `data/rtk-slam-construction2` cache is reused by `trial1` and plain
`./run.sh`. `--data-dir` overrides the exact cache directory for that invocation;
use a different directory for each sequence. All bags together are about 70.9 GB,
with additional space required for models, observation history and map exports.

Each trial uses the same RKO-LIO, graph SLAM, depth and semantic settings, including
deskew, gravity initialization and disabled second downsampling. The selected
sequence names its profile, upstream trajectory run and `pipeline.json` metadata.
Download sizes/checksums and required ROS message types have been verified for
all four releases. Launcher validation does not establish map accuracy; each run
exports checkpoint/sensor-agreement reports for comparison. See
[evaluation conventions](evaluation.md). A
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
The default recording is 10,656,112,640 bytes (10.7 GB). All four ROS 2 sequences
are pinned at that same revision. Downloads
resume through `.part` files and move into place only after size and SHA-256
verification. Cached files are verified on each run. Dataset attribution is
written to `SOURCE.txt` in the cache.

The shared [sequence catalog](../sfm_bringup/sfm_bringup/rtk_sequences.tsv)
records exact sizes and SHA-256 digests for every bag and metadata file. Both
the host downloader and installed bringup package read it. The shared
`calib.yaml` SHA-256 is
`5122c12b6fff44cf6ebea2e41f9ad80e1d24b342dce3e6966e69f8ebf63bb9c7`.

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
The adapter supplies **sparse LiDAR depth projected into the camera**. The default
GPU pipeline adds Depth Pro 2 predictions while preserving measured LiDAR pixels.
Use `--depth-source input` to inspect the sparse measured-depth baseline. Predicted
pixels must not be described as measured dense RGB-D.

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
mapping uses live `/rko_lio/odometry` and consumes `/modified_path` to rebuild
historical RGB/semantic geometry and scene associations after optimization.
See [reconstruction and final export](../sfm/RECONSTRUCTION.md).

The publisher says its released camera timestamps already compensate a -20.6 ms
camera trigger delay. The demo therefore sets `camera_time_offset: 0`.

The first run of each trial must verify the camera/LiDAR overlay and output
coverage before any accuracy or reproducibility claim. GPU runs prepare and
reuse the same SAM3-LiteText/SigLIP 2 engines across trials; `--baseline` disables
semantic inference. The semantic map stores region identities and features,
rather than requiring a fixed class list.

Keep geometry/depth/segmentation settings identical when comparing trajectories.
Later, predicted-depth experiments can replace the depth source with all other
inputs fixed. Projected LiDAR used as mapping input cannot also be treated as an
independent held-out geometry reference.

## Comparing trials

Start with `trial1`, then `trial2` for another traversal of the hall, `trial3` for
outdoor behavior and `trial4` for longer-duration capacity and replay latency.
Use the same playback rate and model/mapper settings. A trial downloads a full
sequence and retains its initialization; do not skip arbitrary initial frames.

In RViz inspect **LiDAR alignment**, RGB/FeatureRegions on the map, and the scene graph
around revisits. Confirm that a real loop closure corrects both geometry and
regions. Dense-depth display is a prediction preview, not an independent quality
reference. In each run compare `semantic_map/run.json` processed/rejected frames,
voxel saturation, map size, pose revision, reconstruction count and merge/split
counts. Region IDs are local to each run and cannot be compared numerically
between different recordings. `pipeline.json` records the trial, sequence,
playback rate and revisions; these counts are diagnostics, not semantic accuracy.

For very long runs, monitor RAM and the observation cache budget as well as
upstream drop warnings. Slower playback may help throughput, but does not remove
the map's voxel limit or the storage required for correction history.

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
