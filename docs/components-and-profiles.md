# Dataset profiles, TF ownership and ROS 2 composition

## Package boundaries

| Package | Responsibility |
| --- | --- |
| `sfm` | `sfm::SemanticSfm` C++ mapper component and optional `sfm_node` standalone executable |
| `sfm_frames` | `sfm_frames::StaticTree` component for explicitly supplied sensor extrinsics |
| `sfm_adapters` | `sfm_adapters::LidarRgbd` component for camera rectification and motion-aligned sparse LiDAR depth |
| `sfm_bringup` | Validate dataset profiles and load TF, adapters and mapper in one component container |

The mapper defaults to relative, generic inputs `rgb/image`, `depth/image`,
`camera_info` and `odometry`. It contains no ZED, Livox, RTK-SLAM or RKO-LIO topic
names. Standard ROS messages form the boundary. Profiles supply dataset routing,
static calibration and optional adapter components. A profile is configuration,
not a format converter.

```mermaid
flowchart LR
    data[Bag or sensor driver] --> adapters[Optional C++ adapter components]
    adapters --> mapper[SemanticSfm component]
    tf[StaticTree component] --> mapper
    pose[External trajectory / SLAM] --> mapper
    mapper --> outputs[Map / trajectory / export]
```

TF, adapters and mapper share a `component_container_mt`. Each node's default
callback group remains mutually exclusive, so mapping state and map export do
not execute concurrently even though different components can run in parallel.

## One profile per dataset or sensor rig

Copy `sfm_bringup/profiles/generic_rgbd.yaml` to your own YAML file:

```yaml
schema_version: 1
name: my_sensor_rig
namespace: /robot1

topics:
  rgb: /my_camera/rectified_rgb
  depth: /my_camera/registered_depth
  camera_info: /my_camera/rectified_camera_info
  odometry: /my_pose_source/odometry
  tf: /tf
  tf_static: /tf_static

# Empty when the bag, URDF/robot_state_publisher or sensor driver owns calibration.
static_transforms: []

mapper:
  leaf_size: 0.1
  pixel_stride: 1
  max_depth: 30.0

adapters: []
```

Run it with the existing Docker launcher:

```bash
./run.sh --profile ./my_dataset.yaml --bag ./data/prepared_bag --cpu
```

`--params` remains available for a conventional mapper ROS parameter file.
Precedence is node defaults, `--params`, profile `mapper`, then explicit launcher
overrides (`--model`, CPU/GPU selection, output path and simulation time).
Use `topics` for routing in new profiles. Profile output routes can also override
`cloud`, `trajectory`, `map_graph` and `save_map` under an optional `outputs`
mapping. Relative topic/service names resolve under the profile namespace;
absolute names remain absolute. Namespaces do not rename coordinate frames.

The same configuration can run without Docker:

```bash
ros2 launch sfm_bringup mapping.launch.py profile:=/absolute/path/my_dataset.yaml use_sim_time:=true
```

This ROS launch entry point loads components; the Docker supervisor additionally
owns bag playback and export/error handling. `ros2 launch sfm semantic_sfm.launch.py`
loads just the mapper in a component container. The standalone executable remains
available as `ros2 run sfm sfm_node`.

## Supplying the TF tree

The TF component supplies **static extrinsics only**. Dynamic world/body poses
remain owned by the SLAM, odometry or trajectory source. Do not also publish static
transforms for children already owned by a bag, driver or URDF publisher.
Validation catches duplicate children, self-edges, cycles, non-finite calibration,
missing values and invalid quaternion norms within the configured tree. It cannot
prove that an external TF publisher is not publishing the same child.

Each configured transform needs:

- `name`: a unique configuration identifier.
- `parent` and `child`: actual TF frame IDs, without leading slashes.
- `translation`: `[x,y,z]` in metres, the child origin expressed in the parent.
- `quaternion`: `[x,y,z,w]`, a unit rotation taking child coordinates into parent coordinates.

No missing translation/rotation is replaced by identity. The explicit synthetic
example in `sfm_bringup/profiles/synthetic_rgbd.yaml` demonstrates syntax and is
used by tests; its calibration must not be applied to real recordings.

The mapper composes:

`T_world_camera = T_world_tracked_body * T_tracked_body_camera_optical`

The body frame comes from `Odometry.child_frame_id`; the world frame comes from
`Odometry.header.frame_id`. The camera frame comes from the RGB message header.
TF is queried at the RGB timestamp. CameraInfo and registered depth must use the
same optical frame and resolution as RGB. No mapper code is needed to support a
different tracked body or camera extrinsic.

If the original data are distorted, unregistered, in different units or use a
custom LiDAR message, an adapter must perform the real conversion. Renaming a
message's frame ID is not calibration, rectification or depth registration.

For all four RTK-SLAM trials, bringup generates the rig profile from the
publisher's calibration. It supplies `imu_link -> lidar_link` and
`imu_link -> camera_optical`; RKO-LIO owns `odom -> imu_link`, and graph SLAM owns
`map -> odom`. See `dataset-selection.md` for calibration direction and timing.

## Adapter component extension

A profile's optional `adapters` list can load installed C++ component plugins:

```yaml
adapters:
  - package: your_adapter_package
    plugin: your_adapter_namespace::YourRegisteredAdapter
    name: depth_adapter
    parameters:
      scale: 1.0
    remappings:
      - [input, /dataset/sensor_topic]
      - [output, /my_camera/registered_depth]
```

The plugin must exist in the
image's installed workspace; startup fails before playback if it cannot load.
Implement adapters with a `rclcpp::NodeOptions` constructor and register them with
`RCLCPP_COMPONENTS_REGISTER_NODE` and `rclcpp_components_register_node(s)`.
Adapter nodes inherit the profile namespace and simulation clock. Route their TF
subscriptions explicitly if the profile uses custom TF topics. Add their package
sources and dependencies to the image when introducing a concrete adapter.

The default demo loads the pinned upstream `rko_lio::ros::OnlineNode` and
`graphslam::GraphBasedSlamComponent` alongside `sfm_adapters::LidarRgbd`.
The adapter accepts compressed camera images and exact-stamp deskewed
`PointCloud2`/`Odometry` pairs. It rectifies the camera, interpolates the body pose
at a preceding image's timestamp, transforms the scan into that camera pose, and
z-buffers camera-axis Z into a sparse `32FC1` depth image. RGB, depth, CameraInfo
and interpolated body odometry share that timestamp. Invalid pixels remain zero.

`playback_topics` optionally restricts bag playback to supported streams.
`finish_services` lists services to call before the mapper export, with
`name`, `type` (`std_srvs/srv/Empty` or `std_srvs/srv/Trigger`) and `timeout` in
seconds. This allows SLAM to finish optimization before the mapper accepts its
final poses and saves a consistent map. These are supervisor lifecycle settings; the native ROS launch entry
point only loads components. For `Empty` services the supervisor cannot infer
success from the response; the default demo additionally checks exported files.

## Intra-process communication and export

The Docker launcher automatically opens RViz2 on a local X11/XWayland desktop.
Its topics are resolved from the same profile as the components, and its fixed
frame is read from the first mapped cloud. Its camera follows the tracked frame
from the input odometry's `child_frame_id`; the pose source must publish the
world-to-body TF for this view. It also receives the configured TF
remappings and simulation-time setting. The native component launch entry point
does not start a viewer. Use `./run.sh --headless` to disable desktop visualization.

Bringup sets `use_intra_process_comms=true` for each loaded component. Inputs use
immutable shared message callbacks through `message_filters`; the mapper transfers
its newly generated cloud to the publisher as a unique pointer. A C++ test
co-locates a source, mapper and sink, checks the map and verifies that all four
input publishers report an intra-process subscription.

This enables ROS 2's intra-process path for co-located C++ publishers/subscribers.
A bag player, RViz, external SLAM node or Python publisher in another process
still uses ROS middleware transport. Image conversion, inference and voxel fusion
still allocate/copy data. Transient-local outputs also retain samples and may
publish through middleware for late subscribers. No end-to-end zero-copy or GPU
memory transport claim is made.

Docker selects Cyclone DDS for those inter-process paths, including bag playback
and RViz2. The XML configuration is separate from dataset profiles and can be
overridden with `--dds-config`; it does not change the mapper's topics or QoS.
See `docker/README.md` for buffer requests, host limits and external publishers.

The mapper exposes `std_srvs/srv/Trigger` at `sfm/save_map` (remappable). The Docker
supervisor calls it and verifies success before stopping the container, so a
component container's successful exit cannot conceal a failed map export. Export
also runs when the mapper component is destroyed/unloaded, and unchanged maps
are not exported twice. A standalone run still propagates export failure as its
process exit code.
