# Pose-corrected geometry and semantic reconstruction

The default Construction Hall demo enables `enable_pose_correction`. It uses
standard ROS messages and does not modify the SLAM submodule. The optimizer
remains the source of camera-pose corrections; geometry and semantic regions are
reconstructed together from the same retained observations.

## Pose contract

The profile routes `correction_odometry` to `/rko_lio/odometry` and
`optimized_path` to `/modified_path`. Correction odometry and optimized path poses
must represent the same robot body. Camera-input odometry can represent another
body or the camera itself, provided it shares the original world frame. Camera extrinsics are applied to each
observation before storage. The optimized path's header names `optimized_frame`
(`map` by default); its pose timestamps identify the original SLAM anchors.

At each anchor, the correction is `optimized_pose * original_pose.inverse()`.
Translation is interpolated linearly and rotations by quaternion slerp between
correction anchors. The endpoint correction is held outside their time span.
This preserves the image-time relative motion and camera extrinsics. It does
not substitute an arbitrary nearest LiDAR pose for the camera pose.
Registered depth and deskewed measurements are treated as camera-local
observations; upstream scan deskew and camera/LiDAR registration remain the
adapter's responsibility.

Original anchor poses are remembered after the bounded high-rate odometry
buffer rolls. A missing original pose, excessive interpolation gap, invalid
quaternion, inconsistent frame or non-increasing anchor timestamps is rejected.
Older path prefixes cannot overwrite a more complete accepted trajectory.
Duplicate paths do not trigger another reconstruction.

## Lossless observation cache

When correction is enabled, every processed observation is retained under
`observations/`: BGR, metric depth, depth weights/provenance, raw prediction
exceptions at measured pixels, masks, legacy labels, region embeddings/quality,
intrinsics, timestamp and original camera pose. Dense predicted pixels already
equal the merged depth; storing only their measured-pixel exceptions preserves
the raw prediction losslessly while avoiding a second dense float image.

Records use versioned little-endian binary data, zlib compression and a checksum.
They are written to a temporary file and renamed before appearing in the index.
Replay decodes one observation at a time. The byte budget defaults to 64 GiB of
compressed records. Reaching it or failing a cache write stops the run visibly;
the mapper does not silently discard observations needed for correction.
The cache contains processed observations, so replay never reruns TensorRT,
SAM/SigLIP 2 or TorchScript inference.

## Reconstruction and identities

An optimized-path revision schedules a background CPU reconstruction. It starts
with fresh geometry, depth-consistency history, candidate support, feature
fusion and scene-graph state, then replays observations in timestamp order under
the corrected camera poses. This can remove bad geometry, merge duplicate
regions and separate regions whose earlier overlap came from pose error.

The live map continues to accept observations under its current pose revision.
A finished reconstruction catches up with the observation tail before replacing
that complete state. Newer pose revisions supersede stale reconstruction jobs.
Large histories therefore introduce correction latency; there is no immediate
whole-map deformation or real-time replay guarantee. During that interval,
SLAM may already have updated the platform's `map -> odom` transform.

Per-observation region correspondences transfer persistent IDs into the rebuilt
map. Matches are assigned one-to-one using shared observation evidence. A merged
region retains a supported previous ID; a split retains one ID and allocates
fresh IDs for the other branches. Updated observation lineage is carried into
later corrections, so a newly split region does not acquire a new ID on every
replay. RGB/semantic geometry, candidate evidence, region bounds, proximity edges
and feature references are rebuilt as one state. Object-level mask evidence,
prototypes, memberships, bounds and proximity edges are rebuilt in that replay
as well; shared observation provenance transfers object identities after surface
identity reconciliation. Ambiguous or unsupported
assignments can still receive new IDs.

## Revisions and final save

`sfm/cloud`, `sfm/scene_graph` and `sfm/revision` share the same snapshot header.
The graph and revision message carry `map_revision` and `pose_revision`; use the
header to join a cloud to its graph. Publication is ordered within one mapper
callback, with normal ROS delivery latency between topics.

On completion, the launcher drains perception, asks SLAM to finish optimization
and save, forwards its final path through `sfm/apply_pose_graph`, then waits for
reconstruction before saving the semantic map. The handoff can freeze later
streamed pose updates. It validates that the saved pose revision matches the
accepted final SLAM revision. Mapper export waits up to 30 minutes for replay.

Artifacts are written into `revisions/revision-<number>/`. An atomic `current`
symlink switch exposes the complete bundle. Root filenames such as `map.pcd`,
`scene_graph.json`, `region_features.f32`, `object_features.f32`, `trajectory.tum` and `run.json` link
through `current`; resolve `current` once when reading multiple files to pin a
revision across a concurrent save. Earlier completed revisions remain available.
Model manifests remain at the run root because the models do not change.

`revision.json` records correction anchors, source frames, replay-cache location,
region correspondences and aliases, plus object correspondences. `observation_regions.u32` preserves current
per-observation region lineage. `run.json` reports reconstruction count, replayed
observations, cache bytes and correction-driven region merges/splits.

## Generic datasets and configuration

Pose correction is opt-in outside the default dataset. Set these mapper/profile
settings and route the original odometry and optimized path topics:

| Setting | Default |
|---|---:|
| `enable_pose_correction` | false; true in the Construction Hall profile |
| `optimized_frame` | `map` |
| `pose_history_samples` | 200000 |
| `pose_history_max_gap` | 0.25 s |
| `observation_cache_gib` | 64 |
| `observation_cache_dir` | `<output_dir>/observations` |

The cache directory must be fresh. Without an output directory it uses a unique
directory under `/tmp`. The `sfm/apply_pose_graph` service accepts a standard
`nav_msgs/Path` and can freeze subsequent streamed updates for a final save.
Generic integrations needing a strict final handoff should call this service
with their desired path before `sfm/save_map`. A scene graph follows the poses
the optimizer supplies; incorrect loop closures and calibration can still
produce an incorrect reconstruction. Validate full-sequence quality on the
target dataset.
